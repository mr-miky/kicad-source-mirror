/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright (C) 2026 KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "pads_binary_parser.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <set>
#include <unordered_set>

#include <fmt/format.h>
#include <geometry/eda_angle.h>
#include <io/pads/pads_binary_utils.h>
#include <ki_exception.h>
#include <wx/log.h>

namespace PADS_IO
{

// Section 4 pad-shape codes. The finger shapes 0 (OF) and 1 (RF) carry a non-zero finLength
// (size B); the round 2 (R) and square 3 (S) never do.
static const std::map<uint8_t, std::string> PAD_SHAPE_NAMES = {
    { 0x00, "OF" }, { 0x01, "RF" }, { 0x02, "R" },  { 0x03, "S" },
    { 0x06, "RT" }, { 0x07, "ST" }, { 0x08, "RA" }, { 0x09, "SA" },
};


// Per-version field layout for the section-4 padstack records. As with the placements, the old
// and new dialects carry the same geometry fields at different offsets.
struct PADSTACK_LAYOUT
{
    int padWidthOff = 0;
    int drillOff = 0;
    int finLenOff = 0;
    int cornerOff = 0;
    int angleOff = 0;
    int layerStartOff = 0;
    int markerOff = 0;
    int shapeOff = 0;
    int layerCountOff = 0;
    int drillStartOff = -1;
    int drillEndOff = -1;
};


static const PADSTACK_LAYOUT& padstackLayout( uint16_t aVersion )
{
    static constexpr PADSTACK_LAYOUT v2021{ .padWidthOff = 24,
                                            .drillOff = 28,
                                            .finLenOff = 32,
                                            .cornerOff = 36,
                                            .angleOff = 40,
                                            .layerStartOff = 44,
                                            .markerOff = 48,
                                            .shapeOff = 49,
                                            .layerCountOff = 50,
                                            .drillStartOff = -1,
                                            .drillEndOff = -1 };
    static constexpr PADSTACK_LAYOUT v2022{ .padWidthOff = 20,
                                            .drillOff = 24,
                                            .finLenOff = 28,
                                            .cornerOff = 32,
                                            .angleOff = 40,
                                            .layerStartOff = 44,
                                            .markerOff = 48,
                                            .shapeOff = 49,
                                            .layerCountOff = 50,
                                            .drillStartOff = 51,
                                            .drillEndOff = 52 };
    static constexpr PADSTACK_LAYOUT vNew{ .padWidthOff = 28,
                                           .drillOff = 32,
                                           .finLenOff = 36,
                                           .cornerOff = 44,
                                           .angleOff = 48,
                                           .layerStartOff = 52,
                                           .markerOff = 56,
                                           .shapeOff = 57,
                                           .layerCountOff = 58,
                                           .drillStartOff = 59,
                                           .drillEndOff = 60 };

    if( aVersion <= 0x2021 )
        return v2021;

    if( aVersion == 0x2022 )
        return v2022;

    return vNew;
}


// The 112-byte header shared by the LINES/DRW owner and item records. Several decoders read the
// same fields (origin, bounding box, run cursors, name, classifier word); one descriptor keeps
// their offsets in a single place. The +24 word has two record-role-dependent meanings, both
// named here: CLASS_WORD in the copper/keepout headers and PIECE_COUNT in the owner-run cursor.
namespace DRW_ITEM
{
    constexpr size_t SIZE = 112;

    // Ring rotation shared by every section-10 record access
    constexpr size_t ROTATION = 68;

    enum FIELD : size_t
    {
        PIECE_START = 8,
        VERTEX_START = 12,
        ARC_START = 16,
        CLASS_WORD = 24,
        PIECE_COUNT = 24,
        SUBTYPE_WORD = 28,
        NAME = 44,
        TYPE_TAG = 84,
        ORIGIN_X = 88,
        ORIGIN_Y = 92,
        BBOX_MIN_X = 96,
        BBOX_MIN_Y = 100,
        BBOX_MAX_X = 104,
        BBOX_MAX_Y = 108
    };
} // namespace DRW_ITEM


// PADS <= v2022 packs the same record into 100 bytes with its own name and origin offsets
namespace DRW_ITEM_V2022
{
    constexpr size_t SIZE = 100;
    constexpr size_t NAME = 32;

    // Legacy section-10 record layout:
    //   +72 = drawing type/class tag
    //   +76 = origin X
    //   +80 = origin Y
    //
    // Using +72 as ORIGIN_X shifted/rotated board-level graphics because the
    // parser interpreted the class tag as X and the real X coordinate as Y.
    constexpr size_t ORIGIN_X = 76;
} // namespace DRW_ITEM_V2022


// Block-class tags carried at DRW_ITEM::TYPE_TAG. 0x4D00 also marks the board-outline item and
// is the library decal marker elsewhere.
namespace DRW_TAG
{
    enum TAG : uint32_t
    {
        COPPER_FILL = 0x00004900,   // filled copper region
        COPPER_FILL_B = 0x0000FF00, // second filled-copper tag, same class/shape
        LINE_ITEM = 0x00004D00      // line/outline item (board outline, v2026 line copper)
    };
} // namespace DRW_TAG


BINARY_PARSER::BINARY_PARSER() = default;


BINARY_PARSER::~BINARY_PARSER() = default;


bool BINARY_PARSER::IsBinaryPadsFile( const wxString& aFileName )
{
    std::vector<uint8_t> header;

    if( !PADS_IO::ReadFileHeader( aFileName, header, 4 ) || header.size() < 4 )
        return false;

    if( !PADS_IO::HasSdbMagic( header, 0xFF ) )
        return false;

    return PADS_SDB::IsSupportedVersion( PADS_IO::getU16LE( header, 2 ) );
}


/// Enabled by setting KICAD_PADS_PROFILE.
static void logParsePhase( const char* aWhat, std::chrono::steady_clock::time_point aStart )
{
    static const bool enabled = getenv( "KICAD_PADS_PROFILE" ) != nullptr;

    if( !enabled )
        return;

    const double ms = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - aStart ).count();

    fputs( fmt::format( "PROF {:<32} {:>8.1f} ms\n", aWhat, ms ).c_str(), stderr );
}


void BINARY_PARSER::Parse( const wxString& aFileName )
{
    std::vector<uint8_t> bytes;

    if( !PADS_IO::ReadFileToBuffer( aFileName, bytes ) )
        THROW_IO_ERROR( "Cannot open or read file" );

    m_sdb.Load( std::move( bytes ) );

    m_version = m_sdb.Version();
    m_generatorVersion.clear();

    // The binary container carries the application-facing format generation
    // as a NUL-terminated CAM_VERSION key/value pair, for example:
    //     CAM_VERSION\0V4.0\0
    // Keep the raw value instead of deriving it from the SDB dialect number:
    // this is what an engineer needs when producing a matching ASCII reference.
    static const std::string camVersionKey = "CAM_VERSION";
    auto camKey = std::search( m_data.begin(), m_data.end(),
                               camVersionKey.begin(), camVersionKey.end() );

    if( camKey != m_data.end() )
    {
        auto value = camKey + static_cast<std::ptrdiff_t>( camVersionKey.size() );

        if( value != m_data.end() && *value == 0 )
            ++value;

        std::string parsed;

        while( value != m_data.end() && *value != 0 && parsed.size() < 32 )
        {
            unsigned char ch = *value++;

            if( ch < 0x20 || ch > 0x7E )
            {
                parsed.clear();
                break;
            }

            parsed.push_back( static_cast<char>( ch ) );
        }

        if( !parsed.empty() && ( parsed.front() == 'V' || parsed.front() == 'v' ) )
            m_generatorVersion = std::move( parsed );
    }

    m_originX = m_sdb.Coords().OriginX();
    m_originY = m_sdb.Coords().OriginY();

    m_parameters.origin.x = static_cast<double>( m_originX );
    m_parameters.origin.y = static_cast<double>( m_originY );

#define KITIME( call )                                                                                                 \
    do                                                                                                                 \
    {                                                                                                                  \
        auto _t0 = std::chrono::steady_clock::now();                                                                   \
        call;                                                                                                          \
        logParsePhase( #call, _t0 );                                                                                   \
    } while( 0 )

    // The call order below is load-bearing; the dependency edges noted at each group fix it.

    // Container state loads the version, origin and parameter block.
    KITIME( parseBoardSetup() );

    // Part placements and the part-cluster groups that reference them.
    KITIME( parsePartPlacements() );
    KITIME( parseClusters() );

    // Padstacks and the decal / part-type tables that linkPartsToDecals joins at the end.
    KITIME( parsePadStacks() );
    KITIME( parseDecalNameTable() );
    KITIME( parsePartTypeTable() );
    KITIME( parsePartDecals() );

    // Sections 10 and 11 are circularly serialized fixed arrays. Reconstruct their direct
    // owner/piece links before any graphic decoder consumes them.
    KITIME( computeSec12CleanRows() );
    KITIME( buildOwnerRuns() );
    KITIME( parseDecalGraphics() );

    KITIME( parseBoardOutlineDirect() );
    KITIME( parseGraphicLines() );

    // Net names first; the net-class and diff-pair passes key off the net records they produce.
    KITIME( parseNetNames() );
    KITIME( parseNetClasses() );
    KITIME( parseDiffPairs() );
    KITIME( parseRoutingRules() );
    KITIME( parseRuleAssociations() );

    KITIME( linkPartsToDecals() );

    // Route-cell coordinate order is selected by each layer's serialized routing direction.
    KITIME( parseLayerStackup() );

    // Structural geometry.
    KITIME( parseTextRecords() );
    KITIME( parseRouteVertices() );
    KITIME( parseKeepouts() );
    KITIME( parseCopperShapes() );
    KITIME( parseCopperPours() );
    KITIME( parseDimensions() );

    KITIME( resolveNetAnchors() );

#undef KITIME

    m_parts.erase( std::remove_if( m_parts.begin(), m_parts.end(),
                                   []( const PART& p )
                                   {
                                       return p.name.empty();
                                   } ),
                   m_parts.end() );
}


const SDB_SECTION* BINARY_PARSER::getSection( int aIndex ) const
{
    return m_sdb.Section( aIndex );
}


double BINARY_PARSER::toBasicCoordX( int32_t aRawValue ) const
{
    return static_cast<double>( aRawValue );
}


double BINARY_PARSER::toBasicCoordY( int32_t aRawValue ) const
{
    return static_cast<double>( aRawValue );
}


double BINARY_PARSER::toBasicAngle( int32_t aRawAngle ) const
{
    if( aRawAngle == 0 )
        return 0.0;

    return static_cast<double>( aRawAngle ) / static_cast<double>( ANGLE_SCALE );
}


void BINARY_PARSER::parseBoardSetup()
{
    // MAXIMUMLAYER lives in the same directly framed *PCB* board-setup parameter block as the
    // coordinate origin.
    if( !m_sdb.Coords().Found() )
        THROW_IO_ERROR( "Missing PADS board origin" );

    uint32_t headerBase = m_sdb.Coords().HeaderBase();

    if( !m_cursor.InBounds( headerBase, 20 ) )
        THROW_IO_ERROR( "Invalid PADS board-setup parameter extent" );

    // Word 4 of the fixed u32 parameter block is the maximum layer count.
    uint32_t maxLayer = m_sdb.RecordAt( headerBase ).U32( 16 );

    if( maxLayer >= 1 && maxLayer <= 64 )
        m_parameters.layer_count = static_cast<int>( maxLayer );
    else
        THROW_IO_ERROR( "Invalid PADS maximum-layer field" );

    // Binary coordinates are BASIC units (1/38100 mil). MILS is only the display unit;
    // coordinate handling uses BASIC mode in the wrapper via SetBasicUnitsMode(true).
    m_parameters.units = UNIT_TYPE::MILS;
}


PART BINARY_PARSER::makePlacementPart( const SDB_RECORD& aRec, int aXOff, std::optional<int> aYOff, int aAngleOff,
                                       int aNameOff, const std::string& aRefDes ) const
{
    PART part;
    part.name = aRefDes;
    part.location.x = toBasicCoordX( aRec.I32( aXOff ) );
    part.location.y = aYOff ? toBasicCoordY( aRec.I32( *aYOff ) ) : 0;
    part.rotation = toBasicAngle( aRec.I32( aAngleOff ) );

    // The side flag is the word at nameOff+28 in both dialects; bit 0 marks a bottom placement.
    part.bottom_layer = ( aRec.U8( aNameOff + 28 ) & 0x01 ) != 0;
    part.units = "M";
    return part;
}


void BINARY_PARSER::parsePartPlacements()
{
    const SDB_SECTION* section = getSection( SECTION::Placements );

    constexpr size_t LOGICAL_ROTATION = 44;

    if( !section )
        THROW_IO_ERROR( "Missing PADS placement controller" );

    if( section->count == 0 )
        return;

    if( section->physicalCount != section->count || section->physicalOffset < LOGICAL_ROTATION
        || ( section->stride != 96 && section->stride != 112 ) )
        THROW_IO_ERROR( "Invalid PADS placement-controller framing" );

    const size_t logicalBase = section->physicalOffset - LOGICAL_ROTATION;

    if( !m_cursor.InBounds( logicalBase, section->totalBytes + LOGICAL_ROTATION ) )
        THROW_IO_ERROR( "Invalid PADS placement-controller extent" );

    for( uint32_t index = 0; index < section->physicalCount; ++index )
    {
        const size_t base = logicalBase + static_cast<size_t>( index ) * section->stride;
        SDB_RECORD   record = m_sdb.RecordAt( static_cast<uint32_t>( base ) );
        std::string  refdes = record.Str( 44, 16 );
        const size_t nextBase = logicalBase + static_cast<size_t>( index + 1 ) * section->stride;
        SDB_RECORD   nextRecord = m_sdb.RecordAt( static_cast<uint32_t>( nextBase ) );

        PART part = makePlacementPart( record, 60, 64, 68, 44, refdes );

        if( section->stride == 112 )
            m_partFieldStart[m_parts.size()] = record.I32( 96 );

        if( section->stride == 96 )
            m_partDecalIndex[m_parts.size()] = nextRecord.U32( 24 );
        else
        {
            m_partTypeIndex[m_parts.size()] = nextRecord.U32( 4 );

            // PADS binary direct-import test v2: the lagged placement record carries
            // the actual selected PARTDECAL as a direct section-14 index at +8.
            // +17 is retained only as a compatibility fallback.
            m_partDecalIndex[m_parts.size()] = nextRecord.U32( 8 );
            m_partDecalAlternate[m_parts.size()] = nextRecord.U8( 17 );

            // Flag 0x10 marks a NAME@DECAL placement outside the parttype alternates
            if( nextRecord.U8( 16 ) & 0x10 )
                m_partDecalIndex[m_parts.size()] = nextRecord.U32( 8 );
        }

        if( section->stride == 112 )
        {
            int32_t clusterId = record.I32( 108 );

            if( clusterId > 0 )
                m_partClusterId[m_parts.size()] = clusterId;
        }

        m_placementObjectToPart[index] = m_parts.size();
        m_parts.push_back( std::move( part ) );
    }
}

void BINARY_PARSER::parseClusters()
{
    // A part cluster is a fixed 60-byte record, id@+0 and name@+4 (char[16], NUL-padded), in
    // cluster order. The stored id and the record's 1-based ordinal both equal the CLSTID the
    // +108 field references. Membership
    // is captured during parsePartPlacements. The old 96-byte placement layout has no room for
    // the +108 CLSTID, so old-format boards carry no clusters.
    //
    // Section 68 directly precedes section 69 in the physical loader stream.
    if( isOldFormat() )
        return;

    const SDB_SECTION* sec68 = getSection( SECTION::Clusters );

    if( !sec68 )
        THROW_IO_ERROR( "Missing PADS cluster controller" );

    if( sec68->count == 0 )
        return;

    if( sec68->stride != 60 )
        THROW_IO_ERROR( "Invalid PADS cluster-controller stride" );

    static constexpr size_t REC_SIZE = 60;
    size_t                  sec69Rec0 = layerStackupBase();

    if( sec69Rec0 == 0 )
        THROW_IO_ERROR( "Missing PADS layer-stackup framing" );

    constexpr size_t SEC69_LEAD_IN = 12;

    if( sec69Rec0 < SEC69_LEAD_IN || sec68->count > ( sec69Rec0 - SEC69_LEAD_IN ) / REC_SIZE )
        THROW_IO_ERROR( "Invalid PADS cluster-controller extent" );

    size_t base = sec69Rec0 - SEC69_LEAD_IN - static_cast<size_t>( sec68->count ) * REC_SIZE;

    for( uint32_t i = 0; i < sec68->count; ++i )
    {
        SDB_RECORD  rec = m_sdb.RecordAt( base + i * REC_SIZE );
        std::string name = rec.Str( 4, 16 );

        // A misaligned base would read non-cluster bytes. The stored ordinal and printable name
        // confirm the run without constraining retained state fields that vary among boards.
        if( rec.U32( 0 ) != i + 1 || name.empty() )
            THROW_IO_ERROR( "Invalid PADS cluster record" );

        PART_CLUSTER cluster;
        cluster.name = std::move( name );
        cluster.id = static_cast<int>( i ) + 1;
        m_clusters.push_back( std::move( cluster ) );
    }
}


void BINARY_PARSER::parsePadStacks()
{
    const SDB_SECTION* entry = getSection( SECTION::PadStacks );
    const SDB_SECTION* layerSection = getSection( SECTION::PadShapes );

    if( !entry || !layerSection )
        THROW_IO_ERROR( "Missing PADS padstack controllers" );

    const uint32_t expectedRecordSize = m_version <= 0x2021 ? 52 : m_version == 0x2022 ? 56 : 64;

    if( entry->physicalCount != entry->count
        || static_cast<uint64_t>( entry->count ) * expectedRecordSize != entry->totalBytes )
        THROW_IO_ERROR( "Invalid PADS padstack-controller framing" );

    if( entry->count == 0 )
        return;

    const uint32_t logicalRotation = m_version == 0x2022 ? 20 : m_version <= 0x2021 ? 24 : 28;

    if( entry->physicalOffset < logicalRotation )
        THROW_IO_ERROR( "Invalid PADS padstack-controller rotation" );

    const PADSTACK_LAYOUT& layout = padstackLayout( m_version );
    uint32_t               recSize = entry->stride;

    // Read one padstack record's default (layer 0) geometry. For finger pads (RF, OF, RC)
    // finLength is the second dimension; round (R) and square (S) reuse sizeA.
    auto readLayer = [&]( uint32_t aBase ) -> PAD_STACK_LAYER
    {
        SDB_RECORD  rec = m_sdb.RecordAt( aBase );
        std::string shapeName = "R";
        auto        shapeIt = PAD_SHAPE_NAMES.find( rec.U8( layout.shapeOff ) );

        if( shapeIt != PAD_SHAPE_NAMES.end() )
            shapeName = shapeIt->second;

        int32_t padWidth = rec.I32( layout.padWidthOff );
        int32_t drill = rec.I32( layout.drillOff );
        int32_t finLength = rec.I32( layout.finLenOff );

        PAD_STACK_LAYER psl;
        psl.layer = -2;
        psl.shape = shapeName;
        psl.sizeA = static_cast<double>( padWidth );
        psl.drill = static_cast<double>( drill );
        psl.corner_radius = std::max( rec.I32( layout.cornerOff ), 0 );

        if( m_version <= 0x2022 )
        {
            constexpr int OLD_NPTH_CLEARANCE = 4 * static_cast<int>( SDB_BASIC_PER_MIL );
            psl.plated = drill > 0 && padWidth - drill > OLD_NPTH_CLEARANCE;
        }
        else
        {
            psl.plated = drill > 0 && drill < padWidth;
        }

        bool isFinger = ( shapeName == "RF" || shapeName == "OF" || shapeName == "RC" );

        if( isFinger )
            psl.rotation = toBasicAngle( rec.I32( layout.angleOff ) );

        if( isFinger && finLength > 0 )
            psl.sizeB = static_cast<double>( finLength );
        else
            psl.sizeB = static_cast<double>( padWidth );

        return psl;
    };

    const uint32_t poolStart = entry->physicalOffset - logicalRotation;
    const uint64_t poolBytes = static_cast<uint64_t>( entry->physicalCount ) * recSize;

    if( !m_cursor.InBounds( poolStart, poolBytes ) )
        THROW_IO_ERROR( "Invalid PADS padstack-pool extent" );

    m_padStackPool.assign( entry->physicalCount, {} );
    m_padStackDrillSpans.assign( entry->physicalCount, { 0, 0 } );
    std::vector<int32_t> maxPadDiameter( entry->physicalCount, 0 );

    const uint32_t layerRecordSize = m_version <= 0x2021 ? 20 : 24;
    const uint32_t layerTableHeaderSize = m_version == 0x2022 ? 64 : m_version <= 0x2021 ? 20 : 24;
    uint64_t       layerTableStart64 = static_cast<uint64_t>( poolStart ) + poolBytes + layerTableHeaderSize;
    const uint64_t layerTableBytes = static_cast<uint64_t>( layerSection->count ) * layerRecordSize;

    if( layerTableBytes != layerSection->totalBytes || layerTableStart64 > m_data.size()
        || layerTableBytes > m_data.size() - layerTableStart64 )
    {
        THROW_IO_ERROR( "Invalid PADS pad-layer-controller framing" );
    }

    const uint32_t layerTableStart = static_cast<uint32_t>( layerTableStart64 );

    // Pad stacks are indexed by their position in the object array; part decals reference them by
    // that stable index.
    for( uint32_t i = 0; i < entry->physicalCount; ++i )
    {
        uint32_t base = poolStart + i * recSize;

        if( m_sdb.RecordAt( base ).U8( layout.markerOff ) != 0xFE )
            continue;
        PAD_STACK_LAYER defaultLayer = readLayer( base );

        // Slotted-drill metadata is carried by the following physical padstack record. Bit 3
        // marks the carrier; +8 is the preceding stack's slot length and +12 its orientation.
        if( m_version >= 0x2024 && defaultLayer.drill > 0 && i + 1 < entry->physicalCount )
        {
            SDB_RECORD nextRec = m_sdb.RecordAt( base + recSize );

            if( ( nextRec.U32( 0 ) & 8U ) != 0 )
            {
                defaultLayer.slot_length = nextRec.I32( 8 );
                defaultLayer.slot_orientation = toBasicAngle( nextRec.I32( 12 ) );
            }
        }

        std::vector<PAD_STACK_LAYER>& layers = m_padStackPool[i];
        layers.push_back( defaultLayer );
        maxPadDiameter[i] = static_cast<int32_t>( defaultLayer.sizeA );

        if( layout.drillStartOff >= 0 && layout.drillEndOff >= 0 )
        {
            m_padStackDrillSpans[i] = { m_cursor.U8At( base + layout.drillStartOff ),
                                        m_cursor.U8At( base + layout.drillEndOff ) };
        }

        SDB_RECORD stackRec = m_sdb.RecordAt( base );
        uint32_t   layerStart = stackRec.U32( layout.layerStartOff );
        uint8_t    layerCount = stackRec.U8( layout.layerCountOff );
        bool       endCursor = m_version == 0x2022;
        // PowerPCB 4 / v0x2017 uses the current row for geometry and the
        // following serialized row for selector/shape ownership.  This is
        // verified against 30382_F02.pcb and its PADS ASCII export: it
        // reconstructs Top/Inner/Bottom/mask padstack rows exactly.
        bool       successorMetadata =
                m_version == 0x2017 || endCursor || m_version == 0x2027;
        bool       rawLayerSelector = ( successorMetadata ) || m_version == 0x2026;

        if( layerCount > 0
            && ( layerSection->count == 0 || layerCount > layerSection->count
                 || ( endCursor
                              ? layerStart > layerSection->count
                              : layerStart >= layerSection->count || layerCount > layerSection->count - layerStart ) ) )
            THROW_IO_ERROR( "Invalid PADS pad-layer range" );

        if( layerCount > 0 )
        {
            const uint32_t controllerPhase = endCursor ? 2 % layerSection->count : 0;

            for( uint32_t layerIdx = 0; layerIdx < layerCount; ++layerIdx )
            {
                // PADS 2022's controller cursor is two rows ahead of the first geometry row.
                // Both observed dialects put selector/shape in each geometry row's successor.
                uint32_t geometryIndex = endCursor ? ( layerStart + layerSection->count - controllerPhase + layerIdx )
                                                             % layerSection->count
                                                   : layerStart + layerIdx;

                // v0x2022's table is a ring, so its successor wraps; without the modulo the last
                // geometry row read past the table. v0x2027's successor is not a ring, and for the
                // last row of the last padstack it lands on the section's exclusive end, which the
                // framing check does not validate. Fall back to the row's own metadata there
                // rather than read whatever section follows.
                uint32_t metadataIndex = geometryIndex;

                if( successorMetadata )
                {
                    metadataIndex = endCursor ? ( geometryIndex + 1 ) % layerSection->count
                                              : geometryIndex + 1;

                    if( metadataIndex >= layerSection->count
                        && !m_cursor.InBounds( layerTableStart + metadataIndex * layerRecordSize, layerRecordSize ) )
                    {
                        metadataIndex = geometryIndex;
                    }
                }
                uint32_t geometryBase = layerTableStart + geometryIndex * layerRecordSize;
                uint32_t metadataBase = layerTableStart + metadataIndex * layerRecordSize;

                // v0x2026 physical section-5 rows start four bytes into the logical
                // row. selector/shape therefore live in the preceding DWORD.
                // pads-walk v0.12 validates this layout on the 0x2026 corpus.
                if( m_version == 0x2026 )
                {
                    if( geometryBase < 4 )
                        THROW_IO_ERROR( "Invalid PADS v0x2026 pad-layer metadata position" );

                    metadataBase = geometryBase - 4;
                }

                SDB_RECORD geometryRec = m_sdb.RecordAt( geometryBase );
                SDB_RECORD metadataRec = m_sdb.RecordAt( metadataBase );
                uint8_t    selector = metadataRec.U8( 0 );
                uint8_t    shapeCode = metadataRec.U8( 1 );
                auto       shapeIt = PAD_SHAPE_NAMES.find( shapeCode );
                maxPadDiameter[i] = std::max( maxPadDiameter[i], geometryRec.I32( 4 ) );

                if( shapeIt == PAD_SHAPE_NAMES.end() )
                    continue;
                PAD_STACK_LAYER layer = defaultLayer;
                layer.layer = selector == 0      ? 0
                              : selector == 0xFF ? -1
                                                 : static_cast<int>( selector )
                                                           + ( rawLayerSelector ? 0 : 1 );
                layer.shape = shapeIt->second;
                layer.sizeA = static_cast<double>( geometryRec.I32( 4 ) );
                int32_t sizeB = geometryRec.I32( 8 );

                if( layer.shape == "RT" || layer.shape == "ST" )
                {
                    layer.sizeB = layer.sizeA;
                    layer.thermal_outer_diameter = std::max( sizeB, 0 );
                }
                else
                {
                    layer.sizeB = sizeB > 0 ? static_cast<double>( sizeB ) : layer.sizeA;
                }

                layers.push_back( std::move( layer ) );
            }
        }
    }
}


/// Rotation between the physical section cursor and the logical record base.
static constexpr int DECAL_NAME_OFFSET = 44;

/// Report a structurally derived physical section base for cross-checking the Kaitai grammar.
/// Enabled by setting KICAD_PADS_SECBASE.
static void logResolvedBase( int aSection, const char* aWhat, size_t aResolved, uint32_t aPhysical )
{
    static const bool enabled = getenv( "KICAD_PADS_SECBASE" ) != nullptr;

    if( !enabled )
        return;

    fprintf( stderr, "SECBASE %d %s resolved=%zu physical=%u\n", aSection, aWhat, aResolved, aPhysical );
}


void BINARY_PARSER::parseDecalNameTable()
{
    // The complete decal-name table is the logical section-14 ring. Each record is 112 bytes
    // with the decal NAME at the physical section cursor, a 0xFFFE
    // sentinel at +64 and the terminal count at +72. Unlike section 10 this table includes vias,
    // connectors and mounting holes, and is indexed directly (base 0) by a parttype's
    // decal_index. The first record is always JMPVIA_AAAAA, used as an anchor sanity check. The
    // +72 count is harvested into m_decalTerminalCount so passives without a section 14
    // descriptor get exact pad counts.
    if( m_version <= 0x2022 )
    {
        parseDecalNameTableOld();
        return;
    }

    // The table is section 14's own records, reached from the corrected payload offset, so no
    // header-size constant is needed.
    static constexpr int REC_SIZE = 112;
    static constexpr int STACK_START_OFFSET = 44;
    static constexpr int SENTINEL_OFFSET = 64;
    static constexpr int START_OFFSET = 68;
    static constexpr int COUNT_OFFSET = 72;
    static constexpr int STACK_COUNT_OFFSET = 88;

    const SDB_SECTION* sec14 = getSection( SECTION::DecalHeader );

    if( !sec14 )
        THROW_IO_ERROR( "Missing PADS decal controller" );

    if( sec14->count == 0 )
        return;

    uint32_t start = sec14->physicalOffset;

    if( start + 12 > m_data.size() || m_sdb.RecordAt( start ).Str( 0, 12 ) != "JMPVIA_AAAAA" )
        THROW_IO_ERROR( "Invalid PADS decal-controller framing" );

    // Bound the file-supplied count before it sizes an allocation or a loop
    if( static_cast<uint64_t>( sec14->count ) * REC_SIZE > m_data.size() - start )
        THROW_IO_ERROR( "Invalid PADS decal-name table extent" );

    m_decalNameTable.clear();
    m_decalNameTable.reserve( sec14->count );

    for( uint32_t k = 0; k < sec14->count; ++k )
    {
        uint32_t   off = start + k * REC_SIZE;
        SDB_RECORD rec = m_sdb.RecordAt( off );

        if( off + REC_SIZE > m_data.size() || rec.U16( SENTINEL_OFFSET ) != SDB_RECORD_SENTINEL )
        {
            m_decalNameTable.emplace_back();
            continue;
        }

        std::string name = rec.Str( 0, 41 );
        m_decalNameTable.push_back( name );

        int32_t startCursor = rec.I32( START_OFFSET );
        int32_t count = rec.I32( COUNT_OFFSET );

        if( !name.empty() && count > 0 && count <= 1000 )
        {
            m_decalTerminalCount.emplace( name, static_cast<uint32_t>( count ) );

            if( startCursor >= 0 )
                m_decalTerminalStart.emplace( name, startCursor );

            int32_t stackCount = rec.I32( STACK_COUNT_OFFSET );

            if( stackCount > 0 && stackCount <= 1000 )
            {
                m_decalStackCount.emplace( name, stackCount );

                int32_t stackStart = rec.I32( STACK_START_OFFSET );

                if( stackStart >= 0 )
                    m_decalStackStart.emplace( name, stackStart );
            }
        }
    }
}


void BINARY_PARSER::parseDecalNameTableOld()
{
    // The v0x2017 through v0x2022 dialects carry the same complete decal-name table the newer
    // ones do, at the same place in their section 14: record 0's name starts at the physical
    // section cursor, 44 bytes into the logical record. Each record holds NAME @ +0, a 0xFFFE
    // sentinel @ +64 that terminates the table, and a terminal count @ +72.
    //
    // The stride is the section's own declared stride, so the 100-byte old and 112-byte new
    // records need no version branch. Verified against all 165 corpus files of every version --
    // the JMPVIA_AAAAA name of record 0 lands exactly on this offset on every one of them, which
    // is what retired the whole-file signature scan this used to do.
    if( m_version > 0x2022 )
        return;

    const SDB_SECTION* sec14 = m_sdb.Section( 14 );

    if( !sec14 || sec14->stride == 0 )
        THROW_IO_ERROR( "Invalid PADS legacy decal controller" );

    static constexpr int STACK_START_OFFSET = 44;
    static constexpr int SENTINEL_OFFSET = 64;
    static constexpr int START_OFFSET = 68;
    static constexpr int COUNT_OFFSET = 72;

    size_t start = sec14->physicalOffset;
    size_t stride = sec14->stride;

    std::vector<std::string>        table;
    std::map<std::string, uint32_t> counts;
    std::map<std::string, int32_t>  starts;
    std::map<std::string, int32_t>  stackCounts;
    std::map<std::string, int32_t>  stackStarts;

    if( start > m_data.size()
        || static_cast<uint64_t>( sec14->count ) * stride > static_cast<uint64_t>( m_data.size() - start ) )
    {
        THROW_IO_ERROR( "Invalid PADS legacy decal-controller extent" );
    }

    table.reserve( sec14->count );

    for( size_t k = 0; k < sec14->count; ++k )
    {
        size_t     off = start + k * stride;
        SDB_RECORD rec = m_sdb.RecordAt( static_cast<uint32_t>( off ) );

        if( rec.U16( SENTINEL_OFFSET ) != SDB_RECORD_SENTINEL )
        {
            table.emplace_back();
            continue;
        }

        std::string name = rec.Str( 0, 40 );
        table.push_back( name );

        if( off + COUNT_OFFSET + 4 <= m_data.size() )
        {
            int32_t count = rec.I32( COUNT_OFFSET );
            int32_t cursor = rec.I32( START_OFFSET );
            int32_t stackCount = rec.I32( 88 );

            if( !name.empty() && count > 0 && count <= 1000 )
            {
                counts.emplace( name, static_cast<uint32_t>( count ) );

                if( cursor >= 0 )
                {
                    // v2017/v2019 store positive terminal cursors as one-based pool ordinals;
                    // zero is the shared first slot used by the built-in via decals.
                    starts.emplace( name, m_version <= 0x2019 && cursor > 0 ? cursor - 1 : cursor );
                }

                if( stackCount > 0 && stackCount <= 1000 )
                {
                    stackCounts.emplace( name, stackCount );

                    // Every dialect stores this cursor, and it has to be read rather than
                    // re-derived by accumulating counts in decal-table order: the slices form
                    // a ring, so the table's first decals do not sit at the front of the pair
                    // pool. On PSTAGE-002 the 36 decals tile 64 slots with STANDARDVIA at 0,
                    // S2 last at 61, then THERMALVIA at 62 and JMPVIA_AAAAA at 63 wrapping
                    // back to 0.
                    int32_t stackStart = rec.I32( STACK_START_OFFSET );

                    if( stackStart >= 0 )
                        stackStarts.emplace( name, stackStart );
                }
            }
        }
    }

    // Record 0 is always the JMPVIA_AAAAA pseudo-decal, so its name doubles as a check that the
    // structural offset landed on the table rather than on unrelated bytes.
    if( table.empty() || table[0] != "JMPVIA_AAAAA" )
        THROW_IO_ERROR( "Invalid PADS legacy decal-controller framing" );

    m_decalNameTable = std::move( table );
    m_decalTerminalCount = std::move( counts );
    m_decalTerminalStart = std::move( starts );
    m_decalStackCount = std::move( stackCounts );
    m_decalStackStart = std::move( stackStarts );
}


void BINARY_PARSER::parsePartTypeTable()
{
    // The parttype-definition table's record size, decal_index field offset, and header framing
    // all differ between dialects. The logical record ring starts 44 bytes before section 17's
    // physical cursor. Modern records are 224 bytes with decal_index at +96; legacy records
    // are 208 bytes with decal_index at +112 (v0x2021 has no parttype-definition layer at all).
    // Verified against 2FOC_4.pcb: the decal_index for DSPIC33FJ128MC802/TP-LC/LMC7101/
    // MOLEX53261_0790 all land on +112 and resolve to their correct ground-truth decal names via
    // m_decalNameTable. Note placements don't reference this table for v0x2022 -- see
    // usesDirectDecalChain -- but it is still populated for potential future use (e.g. rules).
    if( m_version == 0x2021 )
        return;

    const SDB_SECTION* sec17 = getSection( SECTION::ParttypeDefs );

    if( !sec17 || sec17->count == 0 )
        return;

    if( sec17->totalBytes % sec17->count != 0 )
        THROW_IO_ERROR( "Invalid PADS parttype-controller record extent" );

    const uint32_t recSize = sec17->totalBytes / sec17->count;

    if( recSize != 208 && recSize != 224 )
        THROW_IO_ERROR( "Unsupported PADS parttype-controller record stride" );

    const bool     isLegacyLayout = recSize == 208;
    const uint32_t decalOff = isLegacyLayout ? 112 : 96;

    if( sec17->physicalOffset < DECAL_NAME_OFFSET )
        THROW_IO_ERROR( "Invalid PADS parttype-controller framing" );

    uint32_t start = sec17->physicalOffset - DECAL_NAME_OFFSET;

    // The parttype's own name (the *PARTTYPE alias, e.g. a manufacturer part number such as
    // GRM15XR71C103KA86D that resolves to a generic decal like C-0402) sits at +44 in both the
    // 208-byte and 224-byte records.
    const uint32_t nameOff = 44;

    if( !m_cursor.InBounds( start, static_cast<size_t>( sec17->count ) * recSize ) )
        THROW_IO_ERROR( "Invalid PADS parttype-controller extent" );

    m_partTypeDecalIndices.clear();
    m_partTypeDecalIndices.reserve( sec17->count );
    m_partTypeNames.clear();

    m_partTypeNames.reserve( sec17->count );

    for( uint32_t k = 0; k < sec17->count; ++k )
    {
        uint32_t off = start + k * recSize;

        SDB_RECORD           record = m_sdb.RecordAt( off );
        std::vector<int32_t> decalIndices;

        for( uint32_t indexOff = decalOff; !isLegacyLayout && indexOff + 8 <= recSize; indexOff += 8 )
        {
            int32_t decalIndex = record.I32( indexOff );

            if( decalIndex < 0 || record.I32( indexOff + 4 ) != decalIndex )
                break;

            decalIndices.push_back( decalIndex );
        }

        if( isLegacyLayout && record.I32( decalOff ) >= 0 )
            decalIndices.push_back( record.I32( decalOff ) );

        m_partTypeDecalIndices.push_back( std::move( decalIndices ) );

        m_partTypeNames.push_back( record.Str( nameOff, 36 ) );
    }
}


void BINARY_PARSER::parsePartDecals()
{
    // Section 14 is the complete PARTDECAL declaration table. Section 10 is the unrelated
    // board-drawing owner ring; treating its DRW names as decals created phantom definitions.
    for( const std::string& name : m_decalNameTable )
    {
        if( name.empty() )
            continue;
        PART_DECAL decal;
        decal.name = name;
        decal.units = "M";
        m_decals[name] = decal;
    }

    parseTerminals();
}


void BINARY_PARSER::parseTerminals()
{
    const SDB_SECTION* section = getSection( SECTION::TerminalPool );

    if( !section )
        THROW_IO_ERROR( "Missing PADS terminal controller" );

    if( section->count == 0 )
        return;

    const size_t stride = m_version <= 0x2019 ? 20 : 36;
    const size_t base = static_cast<size_t>( section->physicalOffset ) + ( m_version <= 0x2019 ? 16 : 0 );
    const size_t bytes = static_cast<size_t>( section->count ) * stride;

    if( base > m_data.size() || bytes > m_data.size() - base )
        THROW_IO_ERROR( "Invalid PADS terminal-controller extent" );

    struct DIRECT_TERMINAL
    {
        int32_t     x;
        int32_t     y;
        std::string name;
    };

    std::vector<DIRECT_TERMINAL> terminals;
    terminals.reserve( section->count );

    for( uint32_t index = 0; index < section->count; ++index )
    {
        SDB_RECORD record = m_sdb.RecordAt( static_cast<uint32_t>( base + index * stride ) );

        if( m_version <= 0x2019 )
            terminals.push_back( { record.I32( 4 ), record.I32( 8 ), {} } );
        else
            terminals.push_back( { record.I32( 0 ), record.I32( 4 ), record.Str( 20, 4 ) } );
    }

    for( auto& [name, decal] : m_decals )
    {
        auto startIt = m_decalTerminalStart.find( name );
        auto countIt = m_decalTerminalCount.find( name );

        if( startIt == m_decalTerminalStart.end() || countIt == m_decalTerminalCount.end() || startIt->second < 0 )
        {
            continue;
        }

        const size_t start = static_cast<size_t>( startIt->second );
        const size_t count = countIt->second;

        if( start > terminals.size() || count > terminals.size() - start )
            THROW_IO_ERROR( "Invalid PADS decal terminal range" );

        decal.terminals.clear();
        decal.terminals.reserve( count );

        for( size_t index = 0; index < count; ++index )
        {
            const DIRECT_TERMINAL& serialized = terminals[start + index];
            TERMINAL               terminal;
            terminal.x = toBasicCoordX( serialized.x );
            terminal.y = toBasicCoordY( serialized.y );
            terminal.name = serialized.name.empty() ? std::to_string( index + 1 ) : serialized.name;
            decal.terminals.push_back( std::move( terminal ) );
        }
    }

    assignDefaultPadStacks();

    size_t pairCount = 0;

    for( const auto& [name, start] : m_decalStackStart )
    {
        auto countIt = m_decalStackCount.find( name );

        if( start >= 0 && countIt != m_decalStackCount.end() && countIt->second > 0 )
        {
            pairCount = std::max( pairCount, static_cast<size_t>( start ) + static_cast<size_t>( countIt->second ) );
        }
    }

    const size_t pairBase = base + bytes - ( m_version <= 0x2019 ? 16 : 0 );

    if( pairCount > 0 )
    {
        if( pairBase > m_data.size() || pairCount * 8 > m_data.size() - pairBase )
            THROW_IO_ERROR( "Invalid PADS per-pin padstack extent" );

        std::vector<std::pair<int32_t, int32_t>> pairs;
        pairs.reserve( pairCount );

        for( size_t index = 0; index < pairCount; ++index )
        {
            SDB_RECORD record = m_sdb.RecordAt( static_cast<uint32_t>( pairBase + index * 8 ) );

            pairs.emplace_back( record.I32( 0 ), record.I32( 4 ) );
        }

        for( const auto& [name, start] : m_decalStackStart )
        {
            auto decalIt = m_decals.find( name );
            auto countIt = m_decalStackCount.find( name );

            if( decalIt != m_decals.end() && countIt != m_decalStackCount.end() )
                applyPadstackPairs( decalIt->second, pairs, start, countIt->second );
        }
    }

    return;
}


void BINARY_PARSER::assignDefaultPadStacks()
{
    // Global padstack zero is the implicit default until a decal's serialized ordinal-zero pair
    // replaces it. Positive pair ordinals override individual one-based terminals.
    for( auto& [name, decal] : m_decals )
    {
        if( decal.terminals.empty() )
            continue;
        if( !m_padStackPool.empty() && !m_padStackPool[0].empty() )
        {
            decal.pad_stacks[0] = m_padStackPool[0];

            if( !m_padStackDrillSpans.empty() )
                decal.drill_spans[0] = m_padStackDrillSpans[0];
        }
    }
}


void BINARY_PARSER::applyPadstackPairs( PART_DECAL& aDecal, const std::vector<std::pair<int32_t, int32_t>>& aPairs,
                                        int32_t aStart, int32_t aCount )
{
    if( aStart < 0 || aCount <= 0 || static_cast<size_t>( aStart ) + static_cast<size_t>( aCount ) > aPairs.size() )
        THROW_IO_ERROR( "Invalid PADS per-pin padstack range" );

    for( int32_t p = 0; p < aCount; ++p )
    {
        const std::pair<int32_t, int32_t>& pair = aPairs[static_cast<size_t>( aStart ) + p];

        if( pair.first < 0 || static_cast<size_t>( pair.second ) >= m_padStackPool.size()
            || m_padStackPool[pair.second].empty() )
        {
            THROW_IO_ERROR( "Invalid PADS per-pin padstack reference" );
        }

        if( pair.first > 0 && static_cast<size_t>( pair.first ) > aDecal.terminals.size() )
            THROW_IO_ERROR( "Invalid PADS per-pin terminal ordinal" );

        aDecal.pad_stacks[pair.first] = m_padStackPool[pair.second];
        aDecal.drill_spans[pair.first] = m_padStackDrillSpans[pair.second];
    }
}


bool BINARY_PARSER::isValidNetName( const std::string& aName ) const
{
    return !aName.empty() && aName != "___Unassigned_Obstacles_";
}


void BINARY_PARSER::parseNetNames()
{
    if( m_version <= 0x2022 )
        parseNetNamesOld();
    else
        parseNetNamesNew();
}


void BINARY_PARSER::parseNetNamesNew()
{
    std::unordered_set<std::string> existing;

    // Section 23 is a 44-byte-rotated circular array. Its physical cursor is the logical base
    // plus 44 bytes.
    const uint32_t     netRecordSize = m_version == 0x2024 ? 416 : 424;
    constexpr uint32_t NET_NAME = 76;
    constexpr uint32_t NET_NAME_LEN = 48;
    constexpr uint32_t NET_SELF_PTR = 144;
    constexpr uint32_t NET_CLASS_PTR = 148;

    const SDB_SECTION* nets = getSection( SECTION::Nets );

    if( !nets )
        THROW_IO_ERROR( "Missing PADS net controller" );

    if( nets->count == 0 )
        return;

    if( nets->stride != netRecordSize || nets->physicalOffset < 44
        || !m_cursor.InBounds( nets->physicalOffset - 44, nets->physicalBytes ) )
    {
        THROW_IO_ERROR( "Invalid PADS net-controller framing" );
    }

    const size_t base = nets->physicalOffset - 44;

    for( uint32_t i = 0; i < nets->count; ++i )
    {
        SDB_RECORD  rec = m_sdb.RecordAt( base + static_cast<size_t>( i ) * netRecordSize );
        std::string name = rec.Str( NET_NAME, NET_NAME_LEN );

        if( name.empty() || !isValidNetName( name ) || !existing.insert( name ).second )
            continue;
        NET net;
        net.name = name;
        m_nets.push_back( net );
        m_sec23RecordToNet[i] = m_nets.size() - 1;
        m_sec23IndexToNet[i] = name;
        m_netAnchors.push_back( { m_nets.size() - 1, rec.U32( 64 ), rec.U32( 68 ) } );

        if( uint32_t owner = rec.U32( NET_CLASS_PTR ) )
            m_netClassOwner[name] = owner;

        if( uint32_t selfPtr = rec.U32( NET_SELF_PTR ) )
            m_netSelfPtrToName[selfPtr] = name;
    }

    parseNetConnectionsNew();
}


void BINARY_PARSER::parseNetConnectionsNew()
{
    constexpr size_t   RECORD_SIZE = 68;
    constexpr uint32_t MARKER = 0xFE000000;
    constexpr uint32_t FLAG = 0x0000FFFE;

    const SDB_SECTION* connections = getSection( SECTION::Connections );
    const SDB_SECTION* nets = getSection( SECTION::Nets );

    const size_t netRecordSize = m_version == 0x2024 ? 416 : 424;

    if( !connections || !nets )
        THROW_IO_ERROR( "Missing PADS net-connection controllers" );

    if( connections->count == 0 )
        return;

    if( nets->stride != netRecordSize )
        THROW_IO_ERROR( "Invalid PADS net-controller stride" );

    constexpr size_t RING_PREFIX = 36;
    if( connections->physicalBytes != connections->physicalCount * RECORD_SIZE
        || connections->physicalOffset < RING_PREFIX
        || !m_cursor.InBounds( connections->physicalOffset - RING_PREFIX, connections->physicalBytes + RING_PREFIX ) )
    {
        THROW_IO_ERROR( "Invalid PADS net-connection ring extent" );
    }

    auto connectionU32 = [&]( uint32_t aIndex, size_t aField )
    {
        size_t logical =
                connections->physicalOffset - RING_PREFIX + static_cast<size_t>( aIndex ) * RECORD_SIZE + aField;
        return m_cursor.U32At( logical );
    };

    size_t runBase = static_cast<size_t>( connections->physicalOffset ) - RING_PREFIX;
    size_t runCount = static_cast<size_t>( connections->count ) + 1;

    // Record zero is the topology root. The directory count is the number of edges, so the
    // logical ring has one more record than the physical controller: its final 36-byte head is
    // serialized after the controller while record zero's 36-byte prefix precedes it.
    for( uint32_t recordIndex = 0; recordIndex < runCount; ++recordIndex )
    {
        if( ( recordIndex > 0 && ( connectionU32( recordIndex, 20 ) & 0xFFFFFFC0U ) != MARKER )
            || ( recordIndex < connections->count && ( connectionU32( recordIndex, 52 ) & 0xFFFFU ) != FLAG ) )
        {
            THROW_IO_ERROR( "Invalid PADS net-connection ring framing" );
        }
    }

    logResolvedBase( 24, "connRun", runBase, connections ? connections->physicalOffset : 0 );

    using PIN_ID = std::pair<uint32_t, uint32_t>;

    std::map<PIN_ID, size_t> pinIndex;
    std::vector<PIN_ID>      pins;
    std::vector<size_t>      parent;

    auto intern = [&]( const PIN_ID& aPin )
    {
        auto [it, inserted] = pinIndex.emplace( aPin, parent.size() );

        if( inserted )
        {
            pins.push_back( aPin );
            parent.push_back( parent.size() );
        }

        return it->second;
    };

    auto findRoot = [&]( size_t aNode )
    {
        while( parent[aNode] != aNode )
        {
            parent[aNode] = parent[parent[aNode]];
            aNode = parent[aNode];
        }

        return aNode;
    };

    auto join = [&]( const PIN_ID& aPin, const PIN_ID& bPin )
    {
        const size_t indexA = intern( aPin );
        const size_t indexB = intern( bPin );
        const size_t rootA = findRoot( indexA );
        const size_t rootB = findRoot( indexB );

        if( rootA != rootB )
            parent[rootA] = rootB;
    };

    for( uint32_t recordIndex = 0; recordIndex + 1 < runCount; ++recordIndex )
    {
        join( { connectionU32( recordIndex, 60 ), connectionU32( recordIndex + 1, 0 ) },
              { connectionU32( recordIndex, 64 ), connectionU32( recordIndex + 1, 4 ) } );
    }

    std::map<size_t, size_t> componentNet;

    for( const NET_ANCHOR& anchor : m_netAnchors )
    {
        if( anchor.netIndex >= m_nets.size() || anchor.terminalOrdinal == 0 )
            continue;
        const size_t root = findRoot( intern( { anchor.placementObject, anchor.terminalOrdinal } ) );
        auto [it, inserted] = componentNet.emplace( root, anchor.netIndex );

        if( !inserted && it->second != anchor.netIndex )
        {
            // PADS keeps $$$ autoroute aliases as separate net records even after joining
            // their pins into a named signal's connection component.
            const bool existingIsAlias = m_nets[it->second].name.rfind( "$$$", 0 ) == 0;
            const bool incomingIsAlias = m_nets[anchor.netIndex].name.rfind( "$$$", 0 ) == 0;

            if( existingIsAlias && incomingIsAlias )
                continue;
            else if( existingIsAlias != incomingIsAlias )
                it->second = incomingIsAlias ? it->second : anchor.netIndex;
            else
                THROW_IO_ERROR( "Conflicting PADS net anchors '" + m_nets[it->second].name + "' and '"
                                + m_nets[anchor.netIndex].name + "'" );
        }
    }

    for( size_t index = 0; index < pins.size(); ++index )
    {
        auto netIt = componentNet.find( findRoot( index ) );

        if( netIt == componentNet.end() )
            continue;
        const auto [placementObject, terminalOrdinal] = pins[index];
        m_netConnectionEndpoints.push_back( { netIt->second, placementObject, terminalOrdinal } );

        auto partIt = m_placementObjectToPart.find( placementObject );

        if( partIt != m_placementObjectToPart.end() && partIt->second < m_parts.size() )
            m_nets[netIt->second].component_refs.push_back( m_parts[partIt->second].name );
    }
}


void BINARY_PARSER::resolveNetAnchors()
{
    using PIN_KEY = std::pair<std::string, std::string>;

    std::map<PIN_KEY, size_t> pinOwners;

    auto claim = [&]( const NET_ANCHOR& anchor )
    {
        if( anchor.netIndex >= m_nets.size() || anchor.terminalOrdinal == 0 )
            return;

        auto partIt = m_placementObjectToPart.find( anchor.placementObject );

        if( partIt == m_placementObjectToPart.end() || partIt->second >= m_parts.size() )
            return;

        const PART& part = m_parts[partIt->second];
        auto        decalIt = m_decals.find( part.decal );

        if( decalIt == m_decals.end() || anchor.terminalOrdinal > decalIt->second.terminals.size() )
            return;

        const std::string& terminalName = decalIt->second.terminals[anchor.terminalOrdinal - 1].name;

        if( terminalName.empty() )
            return;

        PIN_KEY key = std::make_pair( part.name, terminalName );
        auto [owner, inserted] = pinOwners.emplace( key, anchor.netIndex );

        if( inserted || owner->second == anchor.netIndex )
            return;

        // Zero-edge $$$ placeholders retain a named signal's anchor without owning its pin.
        const bool existingIsAlias = m_nets[owner->second].name.rfind( "$$$", 0 ) == 0;
        const bool incomingIsAlias = m_nets[anchor.netIndex].name.rfind( "$$$", 0 ) == 0;

        if( existingIsAlias && !incomingIsAlias )
            owner->second = anchor.netIndex;
        else if( !existingIsAlias && incomingIsAlias )
            return;
        else if( existingIsAlias && incomingIsAlias )
            return;
        else
            THROW_IO_ERROR( "Conflicting PADS net ownership for pin '" + part.name + "." + terminalName + "'" );
    };

    for( const NET_ANCHOR& endpoint : m_netConnectionEndpoints )
        claim( endpoint );

    for( const NET_ANCHOR& anchor : m_netAnchors )
        claim( anchor );

    for( const auto& [key, netIndex] : pinOwners )
    {
        NET_PIN pin;
        pin.ref_des = key.first;
        pin.pin_name = key.second;
        m_nets[netIndex].pins.push_back( std::move( pin ) );
    }
}


void BINARY_PARSER::parseNetNamesOld()
{
    std::unordered_set<std::string>         existing;
    std::unordered_map<std::string, size_t> netIndexByName;

    // Route and via records address nets by a dense ordinal into the serialized net table, not by
    // the stored net ID. Build the index from that table so a via
    // resolves the net PADS wrote: verified against the ASCII exports' own via nets, 2533 of 2533
    // vias across the v0x2021 corpus resolve to the right name, none to a wrong one.
    m_sec23IndexToNet.clear();

    const std::vector<size_t> netOffsets = oldNetRecordOffsets();

    for( size_t i = 0; i < netOffsets.size(); ++i )
    {
        SDB_RECORD  rec = m_sdb.RecordAt( static_cast<uint32_t>( netOffsets[i] ) );
        std::string name = rec.Str( 12, 48 );

        if( name.empty() || !isValidNetName( name ) )
            continue;
        m_sec23IndexToNet[static_cast<uint32_t>( i )] = name;

        if( existing.insert( name ).second )
        {
            NET net;
            net.name = name;
            m_nets.push_back( net );
            netIndexByName.emplace( name, m_nets.size() - 1 );
        }

        m_sec23RecordToNet[static_cast<uint32_t>( i )] = netIndexByName.at( name );

        if( uint32_t owner = rec.U32( 84 ) )
            m_netClassOwner[name] = owner;
    }

    parseNetConnectionsOld();
}


std::vector<size_t> BINARY_PARSER::oldNetRecordOffsets() const
{
    constexpr uint32_t NET_RECORD_SIZE = 144;

    std::vector<size_t> offsets;
    const SDB_SECTION*  nets = getSection( SECTION::Nets );

    if( !nets || nets->stride != NET_RECORD_SIZE )
        THROW_IO_ERROR( "Invalid PADS legacy net-controller framing" );

    const uint64_t base = static_cast<uint64_t>( nets->physicalOffset ) + 20;

    if( base + static_cast<uint64_t>( nets->count ) * NET_RECORD_SIZE > m_data.size() )
        THROW_IO_ERROR( "Invalid PADS legacy net-controller extent" );

    for( size_t i = 0; i < nets->count; ++i )
        offsets.push_back( base + i * NET_RECORD_SIZE );

    return offsets;
}


void BINARY_PARSER::parseNetConnectionsOld()
{
    constexpr size_t   RECORD_SIZE = 68;
    constexpr uint32_t ENDPOINT_FLAG = 0x0000FFFE;
    constexpr uint32_t MARKER = 0xFE000000;
    constexpr uint32_t NET_RECORD_SIZE = 144;
    constexpr uint32_t NET_FIRST = 8; // index of this net's first connection record
    constexpr uint32_t NET_NAME = 12;
    constexpr uint32_t NET_COUNT = 92; // number of connection records in this net

    const SDB_SECTION* connections = getSection( SECTION::Connections );
    const SDB_SECTION* nets = getSection( SECTION::Nets );

    if( !connections || !nets )
        THROW_IO_ERROR( "Missing PADS legacy net-connection controllers" );

    if( connections->count == 0 )
        return;

    if( nets->stride != NET_RECORD_SIZE )
        THROW_IO_ERROR( "Invalid PADS legacy net-controller stride" );

    const uint64_t base = static_cast<uint64_t>( connections->physicalOffset ) + 16;

    if( base + static_cast<uint64_t>( connections->count ) * RECORD_SIZE > m_data.size() )
    {
        THROW_IO_ERROR( "Invalid PADS legacy net-connection extent" );
    }

    const size_t total = connections->count;

    // Union-find over pin identities, so each net becomes one connected component of the graph
    // the connection records span.
    std::map<std::pair<uint32_t, uint32_t>, size_t> pinIndex;
    std::vector<size_t>                             parent;

    auto intern = [&]( uint32_t aObject, uint32_t aOrdinal )
    {
        auto [it, inserted] = pinIndex.emplace( std::make_pair( aObject, aOrdinal ), parent.size() );

        if( inserted )
            parent.push_back( parent.size() );

        return it->second;
    };

    auto findRoot = [&]( size_t aNode )
    {
        while( parent[aNode] != aNode )
        {
            parent[aNode] = parent[parent[aNode]];
            aNode = parent[aNode];
        }

        return aNode;
    };

    struct CONNECTION
    {
        uint32_t objectA;
        uint32_t ordinalA;
        uint32_t objectB;
        uint32_t ordinalB;
        size_t   pinA;
    };

    std::vector<CONNECTION> stream;
    stream.reserve( total );

    for( size_t i = 0; i < total; ++i )
    {
        SDB_RECORD rec = m_sdb.RecordAt( static_cast<uint32_t>( base + i * RECORD_SIZE ) );

        if( ( rec.U32( 0 ) & 0xFFFFU ) != ENDPOINT_FLAG || ( rec.U32( 36 ) & 0xFFFFFFC0U ) != MARKER )
        {
            THROW_IO_ERROR( "Invalid PADS legacy net-connection ring framing" );
        }

        CONNECTION conn{ rec.U32( 8 ), rec.U32( 16 ), rec.U32( 12 ), rec.U32( 20 ), 0 };

        conn.pinA = intern( conn.objectA, conn.ordinalA );
        size_t pinB = intern( conn.objectB, conn.ordinalB );

        size_t rootA = findRoot( conn.pinA );
        size_t rootB = findRoot( pinB );

        if( rootA != rootB )
            parent[rootA] = rootB;

        stream.push_back( conn );
    }

    std::map<size_t, size_t> componentSize;

    for( size_t i = 0; i < stream.size(); ++i )
    {
        size_t root = findRoot( stream[i].pinA );

        ++componentSize[root];
    }

    auto netRecordName = [&]( size_t aOffset, std::string& aName, uint32_t& aCount, uint32_t& aFirst,
                              uint32_t& aAnchorObject, uint32_t& aAnchorOrdinal )
    {
        if( !m_cursor.InBounds( aOffset, NET_RECORD_SIZE ) )
            return false;

        SDB_RECORD rec = m_sdb.RecordAt( static_cast<uint32_t>( aOffset ) );

        aName = rec.Str( NET_NAME, 48 );
        aCount = rec.U32( NET_COUNT );
        aFirst = rec.U32( NET_FIRST );
        aAnchorObject = rec.U32( 0 );
        aAnchorOrdinal = rec.U32( 4 );

        return !aName.empty() && aCount > 0 && aCount <= connections->count;
    };

    std::map<std::string, size_t> netIndexByName;

    for( size_t i = 0; i < m_nets.size(); ++i )
        netIndexByName.emplace( m_nets[i].name, i );

    std::set<size_t> assignedComponents;

    for( size_t offset : oldNetRecordOffsets() )
    {
        std::string name;
        uint32_t    count = 0;
        uint32_t    edgeIndex = 0;
        uint32_t    anchorObject = 0;
        uint32_t    anchorOrdinal = 0;

        if( !netRecordName( offset, name, count, edgeIndex, anchorObject, anchorOrdinal ) || !isValidNetName( name ) )
            continue;
        if( edgeIndex >= stream.size() )
            THROW_IO_ERROR( "Invalid PADS legacy net edge reference" );

        auto anchor = pinIndex.find( { anchorObject, anchorOrdinal } );

        if( anchor == pinIndex.end() )
            THROW_IO_ERROR( "Invalid PADS legacy net pin anchor" );

        const size_t root = findRoot( anchor->second );

        if( findRoot( stream[edgeIndex].pinA ) != root )
            THROW_IO_ERROR( "Conflicting PADS legacy net anchors" );

        if( count != componentSize[root] )
            THROW_IO_ERROR( "Invalid PADS legacy net component size" );

        if( !assignedComponents.insert( root ).second )
            THROW_IO_ERROR( "Conflicting PADS legacy net component owners" );

        auto netIt = netIndexByName.find( name );

        if( netIt == netIndexByName.end() )
            THROW_IO_ERROR( "Missing PADS legacy net record" );

        for( const CONNECTION& conn : stream )
        {
            if( findRoot( conn.pinA ) != root )
                continue;
            m_netConnectionEndpoints.push_back( { netIt->second, conn.objectA, conn.ordinalA } );
            m_netConnectionEndpoints.push_back( { netIt->second, conn.objectB, conn.ordinalB } );
        }
    }
}


void BINARY_PARSER::parseNetClasses()
{
    if( m_netClassOwner.empty() || m_data.size() < 24 )
        return;

    // Distinct net-class owner pointers; ascending order is net-class declaration order.
    std::set<uint32_t> ownerSet;

    for( const auto& [name, owner] : m_netClassOwner )
        ownerSet.insert( owner );

    std::vector<uint32_t>      owners( ownerSet.begin(), ownerSet.end() );
    std::map<uint32_t, size_t> ownerOrdinal;

    for( size_t k = 0; k < owners.size(); ++k )
        ownerOrdinal[owners[k]] = k;

    std::vector<NET_CLASS_RULE_EDGE> edges = collectNetClassRuleEdges( ownerSet );

    if( edges.empty() )
        return;

    const size_t       NAME_STRIDE = m_version <= 0x2022 ? 28 : 280;
    constexpr size_t   NAME_OFFSET = 8;
    const size_t       NAME_LEN = m_version <= 0x2022 ? 8 : 48;
    const SDB_SECTION* names = getSection( 66 );

    if( !names || names->physicalCount < owners.size()
        || static_cast<uint64_t>( names->physicalOffset ) + owners.size() * NAME_STRIDE > m_data.size() )
    {
        return;
    }

    m_netClasses.clear();
    m_netClasses.resize( owners.size() );

    for( size_t k = 0; k < owners.size(); ++k )
    {
        std::string name = m_sdb.RecordAt( names->physicalOffset + k * NAME_STRIDE ).Str( NAME_OFFSET, NAME_LEN );

        if( name.empty() || !std::isalnum( static_cast<unsigned char>( name[0] ) ) )
            name = "PADS_NetClass_" + std::to_string( k + 1 );

        m_netClasses[k].name = name;
    }

    for( const auto& [net, owner] : m_netClassOwner )
    {
        auto it = ownerOrdinal.find( owner );

        if( it != ownerOrdinal.end() )
            m_netClasses[it->second].nets.push_back( net );
    }

    applyNetClassClearances( edges, ownerOrdinal );

    // Sort for reproducible output.
    for( BIN_NET_CLASS_DEF& nc : m_netClasses )
    {
        std::sort( nc.nets.begin(), nc.nets.end() );
        std::sort( nc.ruleLayers.begin(), nc.ruleLayers.end() );
        nc.ruleLayers.erase( std::unique( nc.ruleLayers.begin(), nc.ruleLayers.end() ), nc.ruleLayers.end() );
    }
}


std::vector<NET_CLASS_RULE_EDGE> BINARY_PARSER::collectNetClassRuleEdges( const std::set<uint32_t>& aOwnerSet )
{
    constexpr size_t   RECORD_SIZE = 28;
    constexpr size_t   RULE_KIND = 0;
    constexpr size_t   RULE_DETAIL_HANDLE = 4;
    constexpr size_t   SCOPE_TYPE = 8;
    constexpr uint32_t NET_CLASS_SCOPE = 0x42;
    constexpr size_t   SCOPE_REFERENCE = 12;
    constexpr size_t   LAYER = 24;

    std::vector<NET_CLASS_RULE_EDGE> edges;
    const SDB_SECTION*               relationships = getSection( 67 );

    if( !relationships || relationships->physicalBytes != relationships->count * RECORD_SIZE )
        return edges;

    for( uint32_t i = 0; i < relationships->count; ++i )
    {
        size_t     off = relationships->physicalOffset + static_cast<size_t>( i ) * RECORD_SIZE;
        SDB_RECORD rec = m_sdb.RecordAt( off );

        if( rec.U32( SCOPE_TYPE ) != NET_CLASS_SCOPE )
            continue;
        uint32_t owner = rec.U32( SCOPE_REFERENCE );

        if( !aOwnerSet.count( owner ) )
            continue;
        edges.push_back( { owner, rec.U32( RULE_KIND ), rec.U32( RULE_DETAIL_HANDLE ),
                           static_cast<int>( rec.U32( LAYER ) ), off } );
    }

    return edges;
}


void BINARY_PARSER::applyNetClassClearances( const std::vector<NET_CLASS_RULE_EDGE>& aEdges,
                                             const std::map<uint32_t, size_t>&       aOwnerOrdinal )
{
    constexpr uint32_t CLEARANCE_RULE_KIND = 0x29;

    for( const NET_CLASS_RULE_EDGE& e : aEdges )
    {
        if( e.ruleKind != CLEARANCE_RULE_KIND )
            continue;
        auto owner = aOwnerOrdinal.find( e.owner );

        if( owner != aOwnerOrdinal.end() )
            m_netClasses[owner->second].ruleLayers.push_back( e.layer );
    }

    const SDB_SECTION* relationships = getSection( 67 );
    const SDB_SECTION* values = getSection( 41 );

    if( !relationships || !values || values->physicalCount == 0 )
        return;

    constexpr size_t RELATIONSHIP_SIZE = 28;
    uint32_t         firstClearanceHandle = UINT32_MAX;

    for( uint32_t i = 0; i < relationships->count; ++i )
    {
        SDB_RECORD rec = m_sdb.RecordAt( relationships->physicalOffset + i * RELATIONSHIP_SIZE );

        if( rec.U32( 0 ) == CLEARANCE_RULE_KIND )
            firstClearanceHandle = std::min( firstClearanceHandle, rec.U32( 4 ) );
    }

    if( firstClearanceHandle == UINT32_MAX )
        return;

    const uint32_t valueStride = m_version == 0x2017 ? 180 : 188;

    for( const NET_CLASS_RULE_EDGE& edge : aEdges )
    {
        if( edge.ruleKind != CLEARANCE_RULE_KIND || edge.layer != 0 || edge.rulePtr < firstClearanceHandle )
            continue;
        uint32_t delta = edge.rulePtr - firstClearanceHandle;

        if( delta % valueStride != 0 )
            continue;
        uint32_t index = delta / valueStride;

        if( index >= values->physicalCount )
            continue;
        auto owner = aOwnerOrdinal.find( edge.owner );

        if( owner == aOwnerOrdinal.end() )
            continue;
        SDB_RECORD         value = m_sdb.RecordAt( values->physicalOffset + index * valueStride );
        BIN_NET_CLASS_DEF& netClass = m_netClasses[owner->second];

        netClass.clearance = value.I32( 12 );
        netClass.viaClearance = value.I32( 20 );
        netClass.minTrackWidth = value.I32( 144 );
        netClass.trackWidth = value.I32( 148 );
        netClass.maxTrackWidth = value.I32( 152 );
        netClass.hasRuleValues = true;
    }
}


void BINARY_PARSER::parseDiffPairs()
{
    constexpr size_t  OBJECT_SIZE = 864;
    constexpr double  F64_INHERIT = -1.0;
    constexpr int32_t I32_INHERIT = -1;

    // Field offsets within the 864-byte DIF_PAIR object.
    constexpr size_t NET_A_HANDLE = 12;    // member-net A; equals a net record's +184 self-handle
    constexpr size_t NET_B_HANDLE = 16;    // member-net B
    constexpr size_t GAP_INHERIT = 40;     // f64 gap, used when the override is inherited
    constexpr size_t GAP_OVERRIDE = 56;    // f64 gap override
    constexpr size_t WIDTH_INHERIT = 592;  // i32 width, used when the override is inherited
    constexpr size_t WIDTH_OVERRIDE = 600; // i32 width override

    const SDB_SECTION* records = getSection( 48 );

    if( !records )
        THROW_IO_ERROR( "Missing PADS differential-pair controller" );

    if( records->physicalCount == 0 || m_netSelfPtrToName.empty() )
        return;

    if( records->physicalBytes != records->physicalCount * OBJECT_SIZE || records->physicalOffset < 8 )
        THROW_IO_ERROR( "Invalid PADS differential-pair framing" );

    const size_t base = records->physicalOffset - 8;

    if( static_cast<uint64_t>( base ) + static_cast<uint64_t>( records->physicalCount ) * OBJECT_SIZE > m_data.size() )
        THROW_IO_ERROR( "Invalid PADS differential-pair extent" );

    std::set<std::pair<std::string, std::string>> seen;

    for( uint32_t i = 0; i < records->physicalCount; ++i )
    {
        size_t     objStart = base + static_cast<size_t>( i ) * OBJECT_SIZE;
        SDB_RECORD obj = m_sdb.RecordAt( objStart );

        if( !m_netSelfPtrToName.count( obj.U32( NET_A_HANDLE ) )
            || !m_netSelfPtrToName.count( obj.U32( NET_B_HANDLE ) ) )
        {
            continue;
        }

        const std::string& nameA = m_netSelfPtrToName.at( obj.U32( NET_A_HANDLE ) );
        const std::string& nameB = m_netSelfPtrToName.at( obj.U32( NET_B_HANDLE ) );

        if( !seen.insert( { nameA, nameB } ).second )
            continue;
        double  gapOverride = obj.F64( GAP_OVERRIDE );
        double  gap = ( gapOverride != F64_INHERIT ) ? gapOverride : obj.F64( GAP_INHERIT );
        int32_t widthOverride = obj.I32( WIDTH_OVERRIDE );
        double  width = ( widthOverride != I32_INHERIT ) ? static_cast<double>( widthOverride )
                                                         : static_cast<double>( obj.I32( WIDTH_INHERIT ) );

        DIFF_PAIR_DEF dp;
        dp.name = nameA + "_" + nameB;
        dp.positive_net = nameA;
        dp.negative_net = nameB;
        dp.gap = ( gap != F64_INHERIT ) ? gap : 0.0;
        dp.width = ( width != static_cast<double>( I32_INHERIT ) ) ? width : 0.0;

        m_diffPairs.push_back( std::move( dp ) );
    }
}


void BINARY_PARSER::parseTextRecords()
{
    const SDB_SECTION* s8 = getSection( SECTION::FreeText );
    const SDB_SECTION* s9 = getSection( SECTION::StringPool );

    constexpr size_t GEOMETRY_BYTES = 36;
    const size_t     recordSize = s8 ? s8->stride : 0;
    const size_t     ringRotation = recordSize >= GEOMETRY_BYTES ? recordSize - GEOMETRY_BYTES : 0;

    if( !s8 || !s9 )
        THROW_IO_ERROR( "Missing PADS text controllers" );

    if( s8->physicalCount == 0 )
        return;

    const bool validStringPool =
            ( s9->physicalBytes == 0 && s9->count == 0 ) || ( s9->stride == 1 && s9->physicalBytes == s9->count );

    if( ( recordSize != 64 && recordSize != 72 ) || s8->physicalOffset < ringRotation || !validStringPool
        || s9->physicalOffset != s8->physicalOffset + s8->physicalBytes )
        THROW_IO_ERROR( "Invalid PADS text-controller framing" );

    const size_t recordBase = s8->physicalOffset - ringRotation;
    const size_t poolBase = s9->physicalOffset;
    const size_t poolHi = poolBase + s9->physicalBytes;

    // The final record's lagged metadata occupies the 36-byte circular-controller tail ending
    // at section 9. Only fields through +28 are consumed from it.
    if( !m_cursor.InBounds( recordBase, s8->physicalBytes + ringRotation )
        || !m_cursor.InBounds( poolBase, s9->physicalBytes ) )
    {
        THROW_IO_ERROR( "Invalid PADS text-controller extent" );
    }

    parsePlacementFields( *s8, recordBase, recordSize, ringRotation );

    // PADS binary direct-import test v2.6: modern decal fields.
    //
    // Modern section-8 field-presentation records are shared by placed PARTs and
    // PARTDECAL defaults. Placement chains terminate with association kind 0x16,
    // while decal chains terminate with 0x0E and carry the DecalHeader index in
    // the low 24 bits. Recover Ref.Des. and Part Type defaults here so a PART
    // without an explicit presentation inherits the decal presentation.
    //
    // Verified display-mode bits in fieldKind & 0xE0:
    //   0x00 NONE
    //   0x20 VALUE
    //   0x60 NAME AND VALUE
    //   0xA0 FULL NAME AND VALUE
    // KiCad's native Reference/Value fields store only the value, therefore all
    // non-NONE PADS modes are represented as visible.
    if( m_version > 0x2022 )
    {
        auto resolveDecalFieldOwner = [&]( uint32_t aStartIndex ) -> int32_t
        {
            std::set<uint32_t> visited;
            uint32_t           index = aStartIndex;

            while( index < s8->physicalCount && visited.insert( index ).second )
            {
                SDB_RECORD metadata =
                        m_sdb.RecordAt( recordBase + static_cast<size_t>( index + 1 ) * recordSize );

                if( metadata.U16( 4 ) != 0xFFFE )
                    return -1;

                const uint32_t association = metadata.U32( 12 );
                const uint8_t  associationKind = static_cast<uint8_t>( association >> 24 );
                const uint32_t target = association & 0x00FFFFFFU;

                if( associationKind == 0x0E )
                    return target < m_decalNameTable.size() ? static_cast<int32_t>( target ) : -1;

                if( associationKind != 0x08 || target >= s8->physicalCount )
                    return -1;

                index = target;
            }

            return -1;
        };

        for( uint32_t fieldIndex = 0; fieldIndex < s8->physicalCount; ++fieldIndex )
        {
            SDB_RECORD geom =
                    m_sdb.RecordAt( recordBase + static_cast<size_t>( fieldIndex ) * recordSize );
            SDB_RECORD metadata =
                    m_sdb.RecordAt( recordBase + static_cast<size_t>( fieldIndex + 1 ) * recordSize );

            if( metadata.U16( 4 ) != 0xFFFE )
                continue;
            const uint32_t presentation = metadata.U32( 24 );
            const uint8_t  fieldKind = static_cast<uint8_t>( presentation >> 16 );
            const uint8_t  labelType = fieldKind & 0x07U; // PADS binary direct-import test v2.7: fieldKind base-type mask

            if( labelType != 0x02 && labelType != 0x03 )
                continue;
            const int32_t ownerIndex = resolveDecalFieldOwner( fieldIndex );

            if( ownerIndex < 0 )
                continue;
            const std::string& decalName = m_decalNameTable[static_cast<size_t>( ownerIndex )];
            auto               decalIt = m_decals.find( decalName );

            if( decalName.empty() || decalIt == m_decals.end() )
                continue;

            ATTRIBUTE attribute;
            attribute.name = labelType == 0x02 ? "Ref.Des." : "Part Type";
            attribute.height = geom.I32( ringRotation );
            attribute.width = geom.I32( ringRotation + 4 );
            attribute.x = geom.I32( ringRotation + 8 );
            attribute.y = geom.I32( ringRotation + 12 );
            attribute.orientation = toBasicAngle( geom.I32( ringRotation + 16 ) );
            attribute.mirrored = geom.I32( ringRotation + 20 ) != 0;
            attribute.bbox_min.x = geom.I32( ringRotation + 24 );
            attribute.bbox_min.y = geom.I32( ringRotation + 28 );
            attribute.bbox_max.x = geom.I32( ringRotation + 32 );
            attribute.bbox_max.y = metadata.I32( 0 );
            attribute.has_bbox = attribute.bbox_max.x > attribute.bbox_min.x
                                 && attribute.bbox_max.y > attribute.bbox_min.y;
            attribute.level = static_cast<int16_t>( presentation & 0xFFFFU );

            const uint8_t displayMode = fieldKind & 0xE0U;
            attribute.visible = displayMode != 0x00U;
            switch( fieldKind & 0x18U )
            {
            case 0x08U:
                attribute.right_reading = RIGHT_READING::ORTHO;
                break;
            case 0x10U:
                attribute.right_reading = RIGHT_READING::ANGLED;
                break;
            default:
                attribute.right_reading = RIGHT_READING::NONE;
                break;
            }

            const uint8_t justify = static_cast<uint8_t>( presentation >> 24 );

            switch( justify & 0x03U )
            {
            case 0:
                attribute.hjust = "LEFT";
                break;

            case 1:
                attribute.hjust = "CENTER";
                break;

            case 2:
                attribute.hjust = "RIGHT";
                break;

            default:
                attribute.hjust = "CENTER";
                break;
            }

            switch( ( justify >> 4 ) & 0x03U )
            {
            case 0:
                attribute.vjust = "DOWN";
                break;

            case 1:
                attribute.vjust = "CENTER";
                break;

            case 2:
                attribute.vjust = "UP";
                break;

            default:
                attribute.vjust = "CENTER";
                break;
            }

            auto& attrs = decalIt->second.attributes;
            auto  existing = std::find_if( attrs.begin(), attrs.end(),
                                           [&]( const ATTRIBUTE& aAttribute )
                                           {
                                               return aAttribute.name == attribute.name;
                                           } );

            if( existing == attrs.end() )
                attrs.push_back( std::move( attribute ) );
            else
                *existing = std::move( attribute );
        }
    }

    parseFreeText( *s8, recordBase, recordSize, ringRotation, poolBase, poolHi );
}


// PADS binary direct-import test v2.8: bbox-fit PART fields
void BINARY_PARSER::parsePlacementFields( const SDB_SECTION& aText, size_t aRecordBase, size_t aRecordSize,
                                          size_t aRingRotation )
{
    auto fieldAttribute = [&]( uint32_t aIndex )
    {
        SDB_RECORD record = m_sdb.RecordAt( aRecordBase + static_cast<size_t>( aIndex ) * aRecordSize );
        ATTRIBUTE  attribute;
        attribute.height = record.I32( aRingRotation );
        attribute.width = record.I32( aRingRotation + 4 );
        attribute.x = record.I32( aRingRotation + 8 );
        attribute.y = record.I32( aRingRotation + 12 );
        attribute.orientation = toBasicAngle( record.I32( aRingRotation + 16 ) );
        attribute.mirrored = record.I32( aRingRotation + 20 ) != 0;

        SDB_RECORD nextRecord =
                m_sdb.RecordAt( aRecordBase + static_cast<size_t>( aIndex + 1 ) * aRecordSize );

        attribute.bbox_min.x = record.I32( aRingRotation + 24 );
        attribute.bbox_min.y = record.I32( aRingRotation + 28 );
        attribute.bbox_max.x = record.I32( aRingRotation + 32 );
        attribute.bbox_max.y = nextRecord.I32( 0 );
        attribute.has_bbox = attribute.bbox_max.x > attribute.bbox_min.x
                             && attribute.bbox_max.y > attribute.bbox_min.y;
        return attribute;
    };

    // PADS binary direct-import test v1: legacy placement field recovery.
    // 96-byte placement records have no +96 field-list head. Section 8 still carries
    // the complete chain: 0x08 links field records and 0x16 terminates at the
    // zero-based placement index. Reconstruct only heads missing from the direct map.
    if( m_version <= 0x2022 && m_partFieldStart.size() < m_parts.size() )
    {
        std::vector<int32_t> predecessor( aText.physicalCount, -1 );
        std::vector<int32_t> placementOwner( aText.physicalCount, -1 );

        for( uint32_t index = 0; index < aText.physicalCount; ++index )
        {
            SDB_RECORD metadata =
                    m_sdb.RecordAt( aRecordBase + static_cast<size_t>( index + 1 ) * aRecordSize );

            if( metadata.U16( 4 ) != 0xFFFE )
                continue;
            uint32_t association = metadata.U32( 12 );
            uint8_t  associationKind = static_cast<uint8_t>( association >> 24 );
            uint32_t target = association & 0x00FFFFFFU;

            if( associationKind == 0x08 )
            {
                if( target >= aText.physicalCount )
                    THROW_IO_ERROR( "Invalid PADS legacy placement field-list link" );

                if( predecessor[target] >= 0 && predecessor[target] != static_cast<int32_t>( index ) )
                    THROW_IO_ERROR( "Ambiguous PADS legacy placement field-list link" );

                predecessor[target] = static_cast<int32_t>( index );
            }
            else if( associationKind == 0x16 )
            {
                if( target >= m_parts.size() )
                    THROW_IO_ERROR( "Invalid PADS legacy placement field-list owner" );

                placementOwner[index] = static_cast<int32_t>( target );
            }
        }

        for( uint32_t terminal = 0; terminal < aText.physicalCount; ++terminal )
        {
            if( placementOwner[terminal] < 0 )
                continue;
            size_t partIndex = static_cast<size_t>( placementOwner[terminal] );

            if( m_partFieldStart.count( partIndex ) )
                continue;
            uint32_t           head = terminal;
            std::set<uint32_t> visited;

            while( predecessor[head] >= 0 )
            {
                if( !visited.insert( head ).second )
                    THROW_IO_ERROR( "Cyclic PADS legacy placement field-list link" );

                head = static_cast<uint32_t>( predecessor[head] );
            }

            m_partFieldStart[partIndex] = static_cast<int32_t>( head );
        }
    }

    for( const auto& [partIndex, fieldStart] : m_partFieldStart )
    {
        if( fieldStart < 0 )
            continue;
        if( partIndex >= m_parts.size() || static_cast<uint32_t>( fieldStart ) >= aText.physicalCount )
            THROW_IO_ERROR( "Invalid PADS placement field-presentation link" );

        std::vector<ATTRIBUTE> attributes;
        std::set<uint32_t>     visited;
        uint32_t               fieldIndex = static_cast<uint32_t>( fieldStart );

        while( true )
        {
            if( !visited.insert( fieldIndex ).second )
                THROW_IO_ERROR( "Cyclic PADS placement field-list link" );

            if( fieldIndex >= aText.physicalCount )
                THROW_IO_ERROR( "Invalid PADS placement field-list link" );

            ATTRIBUTE  attribute = fieldAttribute( fieldIndex );
            SDB_RECORD metadata = m_sdb.RecordAt( aRecordBase + static_cast<size_t>( fieldIndex + 1 ) * aRecordSize );
            uint32_t   presentation = metadata.U32( 24 );
            uint8_t    fieldKind = static_cast<uint8_t>( presentation >> 16 );


            const uint8_t displayMode = fieldKind & 0xE0U;
            attribute.visible = displayMode != 0x00U;
            switch( fieldKind & 0x18U )
            {
            case 0x08U:
                attribute.right_reading = RIGHT_READING::ORTHO;
                break;
            case 0x10U:
                attribute.right_reading = RIGHT_READING::ANGLED;
                break;
            default:
                attribute.right_reading = RIGHT_READING::NONE;
                break;
            }

            const uint8_t justify = static_cast<uint8_t>( presentation >> 24 );

            switch( justify & 0x03U )
            {
            case 0:
                attribute.hjust = "LEFT";
                break;

            case 1:
                attribute.hjust = "CENTER";
                break;

            case 2:
                attribute.hjust = "RIGHT";
                break;

            default:
                attribute.hjust = "CENTER";
                break;
            }

            switch( ( justify >> 4 ) & 0x03U )
            {
            case 0:
                attribute.vjust = "DOWN";
                break;

            case 1:
                attribute.vjust = "CENTER";
                break;

            case 2:
                attribute.vjust = "UP";
                break;

            default:
                attribute.vjust = "CENTER";
                break;
            }

            if( ( fieldKind & 0x07U ) == 0x03 )
                attribute.name = "Part Type";
            else if( ( fieldKind & 0x07U ) == 0x02 )
                attribute.name = "Ref.Des.";

            if( !attribute.name.empty() )
                attributes.push_back( std::move( attribute ) );

            uint32_t association = metadata.U32( 12 );

            uint8_t associationKind = static_cast<uint8_t>( association >> 24 );

            if( associationKind == 0x16 )
            {
                if( ( association & 0x00FFFFFFU ) != partIndex )
                    THROW_IO_ERROR( "Mismatched PADS placement field-list owner" );

                break;
            }

            if( associationKind != 0x08 )
                THROW_IO_ERROR( "Invalid PADS placement field-list terminator" );

            fieldIndex = association & 0x00FFFFFFU;
        }

        m_parts[partIndex].attributes = std::move( attributes );
    }
}


void BINARY_PARSER::parseFreeText( const SDB_SECTION& aText, size_t aRecordBase, size_t aRecordSize,
                                   size_t aRingRotation, size_t aPoolBase, size_t aPoolHi )
{
    auto cStringStartAt = [this, aPoolHi]( size_t aAbs ) -> bool
    {
        if( aAbs >= aPoolHi )
            return false;

        size_t e = aAbs;

        while( e < aPoolHi && m_data[e] != 0 )
        {
            if( m_data[e] < 0x20 || m_data[e] >= 0x7F )
                return false;

            ++e;
        }

        return e > aAbs;
    };

    for( uint32_t index = 0; index < aText.physicalCount; ++index )
    {
        SDB_RECORD geom = m_sdb.RecordAt( aRecordBase + static_cast<size_t>( index ) * aRecordSize );
        SDB_RECORD meta = m_sdb.RecordAt( aRecordBase + static_cast<size_t>( index + 1 ) * aRecordSize );

        if( meta.U16( 4 ) != 0xFFFE || meta.U32( 12 ) != 0 || ( aRecordSize == 72 && meta.U32( 28 ) != 0x49000000 ) )
            continue;
        uint32_t layerWord = meta.U32( 24 );

        // PADS binary direct-import test v2.3: free-text justification.
        //
        // layerWord layout verified against matching binary/ASCII test boards:
        //
        //   bits  0..7   PADS layer
        //   bits 16..23  free-text class marker (0x20)
        //   bits 24..25  horizontal justification: 0=LEFT, 1=CENTER, 2=RIGHT
        //   bits 28..29  vertical justification:   0=DOWN, 1=CENTER, 2=UP
        //
        // The old test compared the complete upper 16 bits with 0x0020, which
        // accidentally accepted LEFT/DOWN only and discarded CENTER/RIGHT text.
        if( ( layerWord & 0x00FF0000U ) != 0x00200000U
            || geom.I32( aRingRotation ) <= 0
            || geom.I32( aRingRotation + 4 ) <= 0 )
        {
            continue;
        }

        size_t soff = aPoolBase + meta.U32( 8 );

        if( soff < aPoolBase || soff >= aPoolHi || ( soff != aPoolBase && m_data[soff - 1] != 0 )
            || !cStringStartAt( soff ) )
        {
            continue;
        }

        std::string content = m_sdb.RecordAt( soff ).Str( 0, aPoolHi - soff );

        if( content.empty() )
            continue;
        int32_t height = geom.I32( aRingRotation );
        int32_t linewidth = geom.I32( aRingRotation + 4 );
        int32_t x = geom.I32( aRingRotation + 8 );
        int32_t y = geom.I32( aRingRotation + 12 );
        int32_t angleRaw = geom.I32( aRingRotation + 16 );

        TEXT text;
        text.content = content;
        text.location.x = toBasicCoordX( x );
        text.location.y = toBasicCoordY( y );
        text.height = static_cast<double>( height );
        text.width = static_cast<double>( linewidth );
        text.layer = static_cast<int>( layerWord & 0xFF );
        text.rotation = toBasicAngle( angleRaw );
        text.mirrored = geom.I32( aRingRotation + 20 ) != 0;

        // Explicit PADS mirror flag. It is independent of the selected layer:
        // a Bottom-layer text is not automatically mirrored by PADS.
        text.mirrored = geom.I32( aRingRotation + 20 ) != 0;

        // PADS binary direct-import test v2.4: section-8 bbox wraps across the
        // circular record boundary.  The geometry tail stores minX/minY/maxX;
        // maxY is DWORD 0 of the lagged metadata record used by this text.
        text.bbox_min.x = static_cast<double>( geom.I32( aRingRotation + 24 ) );
        text.bbox_min.y = static_cast<double>( geom.I32( aRingRotation + 28 ) );
        text.bbox_max.x = static_cast<double>( geom.I32( aRingRotation + 32 ) );
        text.bbox_max.y = static_cast<double>( meta.I32( 0 ) );
        text.has_bbox = text.bbox_max.x > text.bbox_min.x && text.bbox_max.y > text.bbox_min.y;

        const uint8_t justify = static_cast<uint8_t>( layerWord >> 24 );

        switch( justify & 0x03U )
        {
        case 0:
            text.hjust = "LEFT";
            break;

        case 1:
            text.hjust = "CENTER";
            break;

        case 2:
            text.hjust = "RIGHT";
            break;

        default:
            text.hjust = "CENTER";
            break;
        }

        switch( ( justify >> 4 ) & 0x03U )
        {
        case 0:
            text.vjust = "DOWN";
            break;

        case 1:
            text.vjust = "CENTER";
            break;

        case 2:
            text.vjust = "UP";
            break;

        default:
            text.vjust = "CENTER";
            break;
        }

        m_texts.push_back( text );
    }
}


// Section 60 is a heterogeneous node table (via records, route corner nodes, free slots),
// discriminated by a type byte four bytes from the end of its circular fixed-stride record.
// Every other field is defined relative to that byte T and is stride-independent:
//   T-27  i32 raw X                    T-23  i32 raw Y
//   T+0   u8  type (0x0E = via)        T+1   u16 net index, biased by 3 (see parseNetNamesNew)
//   T+5   u8  saved start layer         T+6   u8  saved end layer
//   T+9   u32 local attribute graph handle (0 = no local overrides)
// The layer numbers are stored in the low five bits of the following logical record's head.
// Valid, unequal in-range endpoints distinguish vias from other 0x0E junctions.
// The logical ring begins stride-31 bytes before the direct physical section-60 extent. Verified
// against the compiled Kaitai view on all 597 distinct corpus binaries.
//
// The T+1 net index is real and exact for vias. Grouping vias by its raw value reproduces the
// true per-net partition at 100% purity on BR350430B (42 vias) and OC_LTE_BASEBAND (3943),
// against a 7-9% shuffled-value control, so the field identifies the net even where the name
// lookup cannot. Only the 0-2 slots, whose nets live outside section 23, fail to resolve.
//
// The other row types are a different matter. No u16 field anywhere in the record resolves a net
// for the 0x16 or 0x00 rows above 4.2%, against a 0.14% random-assignment control and a
// section-23 name table independently verified as 979 of 980 real net names, so per-node net
// membership for non-via nodes is not in this table and has to come from somewhere else. The
// section-23 self-pointer route is untested rather than negative -- only 73 of 983 records carry
// that field on the file it was tried on.
static constexpr int VIA_TYPE = 0x0E;


static bool viaRecordValid( const BINARY_CURSOR& aCur, size_t aTypeByte )
{
    return aCur.U8At( aTypeByte ) == VIA_TYPE && aCur.U8At( aTypeByte + 4 ) == 0x17
           && ( aCur.U8At( aTypeByte + 5 ) & 0x02 ) != 0;
}


std::map<uint32_t, size_t> BINARY_PARSER::parseRouteJunctionNets() const
{
    constexpr uint32_t JUNCTION_TAG = 0x3C000000;
    constexpr uint32_t ROUTE_CHAIN_TAG = 0x18000000;
    constexpr uint32_t TAG_MASK = 0xFF000000;
    constexpr uint32_t INDEX_MASK = 0x00FFFFFF;

    const SDB_SECTION* relationships = getSection( 49 );
    const SDB_SECTION* junctions = getSection( SECTION::Vias );
    const SDB_SECTION* nets = getSection( SECTION::Nets );
    const SDB_SECTION* routeChains = getSection( SECTION::Connections );

    if( !relationships || !junctions || !nets || !routeChains )
        THROW_IO_ERROR( "Missing PADS route-relationship controllers" );

    std::map<uint32_t, size_t>               result;
    std::vector<std::pair<uint32_t, size_t>> junctionSignals;
    size_t                                   cursor = relationships->physicalOffset;
    const size_t                             end = cursor + relationships->physicalBytes;
    size_t                                   signalIndex = 0;

    auto readU32 = [&]()
    {
        if( cursor > end || end - cursor < 4 )
            THROW_IO_ERROR( "Invalid PADS route-relationship extent" );

        uint32_t value = m_cursor.U32At( cursor );
        cursor += 4;
        return value;
    };

    while( cursor < end )
    {
        if( signalIndex >= nets->count )
            THROW_IO_ERROR( "Invalid PADS route-relationship signal count" );

        for( int direction = 0; direction < 2; ++direction )
        {
            uint32_t numRelationships = readU32();

            for( uint32_t relationship = 0; relationship < numRelationships; ++relationship )
            {
                uint32_t objectId = readU32();
                uint32_t numValues = readU32();

                if( numValues > ( end - cursor ) / 4 )
                    THROW_IO_ERROR( "Invalid PADS route-relationship value count" );

                uint32_t expectedObjectTag = direction == 0 ? JUNCTION_TAG : ROUTE_CHAIN_TAG;
                uint32_t objectIndex = objectId & INDEX_MASK;
                uint32_t objectLimit = direction == 0 ? junctions->count : routeChains->count;

                if( ( objectId & TAG_MASK ) != expectedObjectTag || objectIndex >= objectLimit )
                    THROW_IO_ERROR( "Invalid PADS route-relationship object identifier" );

                if( direction == 0 )
                {
                    junctionSignals.emplace_back( objectIndex, signalIndex );
                }

                uint32_t expectedValueTag = direction == 0 ? ROUTE_CHAIN_TAG : JUNCTION_TAG;
                uint32_t valueLimit = direction == 0 ? routeChains->count : junctions->count;

                for( uint32_t valueIndex = 0; valueIndex < numValues; ++valueIndex )
                {
                    uint32_t value = readU32();

                    if( ( value & TAG_MASK ) != expectedValueTag || ( value & INDEX_MASK ) >= valueLimit )
                        THROW_IO_ERROR( "Invalid PADS route-relationship member identifier" );
                }
            }
        }

        ++signalIndex;
    }

    if( cursor != end || ( signalIndex != m_nets.size() && signalIndex != nets->count ) )
        THROW_IO_ERROR( "Invalid PADS route-relationship framing" );

    for( const auto& [junctionIndex, sourceSignalIndex] : junctionSignals )
    {
        std::optional<size_t> netIndex;

        if( signalIndex == nets->count )
        {
            auto netIt = m_sec23RecordToNet.find( static_cast<uint32_t>( sourceSignalIndex ) );

            if( netIt != m_sec23RecordToNet.end() )
                netIndex = netIt->second;
        }
        else
        {
            netIndex = sourceSignalIndex;
        }

        if( !netIndex )
            continue;
        auto [it, inserted] = result.emplace( junctionIndex, *netIndex );

        if( !inserted && it->second != *netIndex )
            THROW_IO_ERROR( "Conflicting PADS route-junction relationship" );
    }

    return result;
}



void BINARY_PARSER::parseRoutingRules()
{
    m_routingRules.clear();

    // The field semantics below are currently proved on the controlled 0x2026
    // PCB/ASCII corpus. Other SDB versions have different physical strides,
    // so keep them untouched until independently validated.
    if( m_version != 0x2026 )
        return;

    const SDB_SECTION* section = getSection( SECTION::RoutingRules );

    if( !section || section->physicalCount == 0 )
        return;

    constexpr uint32_t ROUTING_RULE_STRIDE = 40;
    constexpr uint32_t VIA_SHARE_MASK = 0x00000004;
    constexpr uint32_t TRACE_SHARE_MASK = 0x00001008;
    constexpr uint32_t SHOVE_MASK = 0x00000800;
    constexpr uint32_t RIPUP_MASK = 0x00002000;
    constexpr uint32_t AUTO_ROUTE_MASK = 0x00004000;
    constexpr uint32_t SHOVE_PROTECTED_MASK = 0x00010000;
    constexpr uint32_t ASSIGNED_OPTION_MASK = 0x0001780C;

    if( section->physicalBytes
        != static_cast<uint64_t>( section->physicalCount ) * ROUTING_RULE_STRIDE )
    {
        THROW_IO_ERROR( "Invalid PADS routing-rule controller framing" );
    }

    m_routingRules.reserve( section->physicalLiveCount );

    for( uint32_t index = 0; index < section->physicalCount; ++index )
    {
        const size_t off =
                static_cast<size_t>( section->physicalOffset )
                + static_cast<size_t>( index ) * ROUTING_RULE_STRIDE;

        if( !m_cursor.InBounds( off, ROUTING_RULE_STRIDE ) )
            THROW_IO_ERROR( "Invalid PADS routing-rule slot extent" );

        SDB_RECORD record = m_sdb.RecordAt( static_cast<uint32_t>( off ) );

        const uint32_t slotState = record.U32( 0 );
        const uint32_t savedHandle04 = record.U32( 4 );

        // Same live-slot predicate used by PADS_SDB::parsePhysicalFraming().
        if( slotState >= 0x80000000 || savedHandle04 == 0 )
            continue;

        BIN_ROUTING_RULE_DEF rule;
        rule.physicalOffset = off;
        rule.savedHandle04 = savedHandle04;
        rule.savedHandle08 = record.U32( 8 );
        rule.lengthMinimizationType = record.I32( 0x0C );
        rule.routePriority = record.I32( 0x10 );
        rule.optionFlags = record.U32( 0x14 );
        rule.validLayerMask = record.U32( 0x18 );
        rule.maxNumberOfVias = record.I32( 0x20 );

        rule.viaShare = ( rule.optionFlags & VIA_SHARE_MASK ) == 0;
        rule.shove = ( rule.optionFlags & SHOVE_MASK ) == 0;
        rule.ripup = ( rule.optionFlags & RIPUP_MASK ) == 0;
        rule.autoRoute = ( rule.optionFlags & AUTO_ROUTE_MASK ) == 0;
        rule.shoveProtected = ( rule.optionFlags & SHOVE_PROTECTED_MASK ) == 0;

        rule.traceShareRaw = rule.optionFlags & TRACE_SHARE_MASK;

        if( rule.traceShareRaw == 0 )
            rule.traceShare = true;
        else if( rule.traceShareRaw == TRACE_SHARE_MASK )
            rule.traceShare = false;
        else
            rule.traceShare.reset();

        rule.unmappedFlags = rule.optionFlags & ~ASSIGNED_OPTION_MASK;


        m_routingRules.push_back( std::move( rule ) );
    }

    if( m_routingRules.size() != section->physicalLiveCount )
        THROW_IO_ERROR( "PADS routing-rule live-slot count mismatch" );
}



void BINARY_PARSER::parseRuleAssociations()
{
    m_ruleAssociations.clear();

    if( m_version != 0x2026 )
        return;

    constexpr uint32_t ASSOCIATION_SIZE = 28;
    constexpr uint32_t ROUTING_RULE_KIND = 46;
    constexpr uint32_t ROUTING_RULE_STRIDE = 40;
    constexpr uint32_t ROUTING_HANDLE_BIAS = 8;
    constexpr uint32_t NET_SCOPE = 0x17;
    constexpr uint32_t CONNECTION_SCOPE = 0x18;
    constexpr uint32_t DEFAULT_SCOPE = 0x03;
    constexpr uint32_t NET_CLASS_SCOPE = 0x42;
    constexpr uint32_t PAGE_DESCRIPTOR_SIZE = 12;

    const SDB_SECTION* associations = getSection( SECTION::RuleAssociations );

    if( !associations || associations->count == 0 )
        return;

    if( associations->physicalBytes
        != static_cast<uint64_t>( associations->count ) * ASSOCIATION_SIZE )
    {
        THROW_IO_ERROR( "Invalid PADS rule-association controller framing" );
    }

    const SDB_SECTION* pageDirectory = getSection( 26 );
    const int pageTags[] = { 65, 66, 45, 46, 47, 48, 41, 42, 74 };

    uint64_t totalPageDescriptors = 0;

    for( int tag : pageTags )
    {
        if( const SDB_SECTION* section = getSection( tag ) )
            totalPageDescriptors += section->totalBytes;
    }

    if( !pageDirectory
        || pageDirectory->physicalBytes
                   != static_cast<uint64_t>( pageDirectory->count ) * PAGE_DESCRIPTOR_SIZE
        || totalPageDescriptors > pageDirectory->count )
    {
        THROW_IO_ERROR( "Invalid PADS rule page-descriptor directory" );
    }

    size_t descriptor =
            static_cast<size_t>( pageDirectory->physicalOffset )
            + static_cast<size_t>( pageDirectory->count - totalPageDescriptors )
                      * PAGE_DESCRIPTOR_SIZE;

    for( int tag : { 65, 66, 45 } )
    {
        if( const SDB_SECTION* section = getSection( tag ) )
            descriptor += static_cast<size_t>( section->totalBytes ) * PAGE_DESCRIPTOR_SIZE;
    }

    const SDB_SECTION* routing = getSection( SECTION::RoutingRules );

    if( !routing )
        THROW_IO_ERROR( "Missing PADS routing-rule controller" );

    struct ROUTING_PAGE
    {
        uint32_t allocationBegin = 0;
        uint32_t allocationEnd = 0;
        uint32_t numRecords = 0;
        size_t   firstPhysicalIndex = 0;
    };

    std::vector<ROUTING_PAGE> routingPages;
    size_t firstPhysicalIndex = 0;

    for( uint32_t page = 0; page < routing->totalBytes; ++page )
    {
        if( !m_cursor.InBounds( descriptor, PAGE_DESCRIPTOR_SIZE ) )
            THROW_IO_ERROR( "Invalid PADS routing-rule page descriptor" );

        ROUTING_PAGE p;
        p.allocationBegin = m_cursor.U32At( descriptor + 0 );
        p.allocationEnd = m_cursor.U32At( descriptor + 4 );
        p.numRecords = m_cursor.U32At( descriptor + 8 );
        p.firstPhysicalIndex = firstPhysicalIndex;

        if( p.allocationEnd < p.allocationBegin
            || static_cast<uint64_t>( p.numRecords ) * ROUTING_RULE_STRIDE
                       > static_cast<uint64_t>( p.allocationEnd - p.allocationBegin ) )
        {
            THROW_IO_ERROR( "Invalid PADS routing-rule page range" );
        }

        routingPages.push_back( p );
        firstPhysicalIndex += p.numRecords;
        descriptor += PAGE_DESCRIPTOR_SIZE;
    }

    if( firstPhysicalIndex != routing->physicalCount )
        THROW_IO_ERROR( "PADS routing-rule descriptor count mismatch" );

    auto resolveRoutingRule =
            [&]( uint32_t aHandle ) -> std::optional<size_t>
    {
        for( const ROUTING_PAGE& page : routingPages )
        {
            if( aHandle < page.allocationBegin + ROUTING_HANDLE_BIAS )
                continue;

            const uint64_t delta =
                    static_cast<uint64_t>( aHandle )
                    - page.allocationBegin - ROUTING_HANDLE_BIAS;

            if( delta % ROUTING_RULE_STRIDE != 0 )
                continue;

            const size_t slot = static_cast<size_t>( delta / ROUTING_RULE_STRIDE );

            if( slot >= page.numRecords )
                continue;

            const size_t physicalIndex = page.firstPhysicalIndex + slot;
            const size_t physicalOffset =
                    static_cast<size_t>( routing->physicalOffset )
                    + physicalIndex * ROUTING_RULE_STRIDE;

            // m_routingRules contains live slots only, so a physical slot
            // ordinal is not necessarily a vector index when the allocator
            // contains free entries. Resolve by the stored physical offset.
            for( size_t liveIndex = 0; liveIndex < m_routingRules.size(); ++liveIndex )
            {
                if( m_routingRules[liveIndex].physicalOffset == physicalOffset )
                    return liveIndex;
            }

            return {};
        }

        return {};
    };

    auto scopeLabel =
            [&]( uint32_t aType, uint32_t aReference ) -> std::string
    {
        if( aType == DEFAULT_SCOPE && aReference == 0x03000000 )
            return "DEFAULT";

        if( aType == NET_SCOPE && aReference >= 0x17000000 )
        {
            const uint32_t ordinal = aReference - 0x17000000;
            auto it = m_sec23RecordToNet.find( ordinal );

            if( it != m_sec23RecordToNet.end() && it->second < m_nets.size() )
                return "NET " + m_nets[it->second].name;

            return "NET[" + std::to_string( ordinal ) + "]";
        }

        if( aType == CONNECTION_SCOPE && aReference >= 0x18000000 )
        {
            const uint32_t ordinal = aReference - 0x18000000;
            return "CONNECTION[" + std::to_string( ordinal ) + "]";
        }

        if( aType == NET_CLASS_SCOPE )
        {
            char buffer[32];
            std::snprintf( buffer, sizeof( buffer ), "NETCLASS[0x%08X]", aReference );
            return buffer;
        }

        char buffer[64];
        std::snprintf( buffer, sizeof( buffer ), "type=0x%X ref=0x%08X",
                       aType, aReference );
        return buffer;
    };

    const SDB_SECTION* clearanceValues = getSection( 41 );
    constexpr uint32_t CLEARANCE_RULE_KIND = 41;
    constexpr uint32_t CLEARANCE_VALUE_STRIDE = 188;
    uint32_t firstClearanceHandle = UINT32_MAX;

    for( uint32_t index = 0; index < associations->count; ++index )
    {
        SDB_RECORD rec = m_sdb.RecordAt(
                associations->physicalOffset
                + static_cast<size_t>( index ) * ASSOCIATION_SIZE );

        if( rec.U32( 0 ) == CLEARANCE_RULE_KIND )
            firstClearanceHandle = std::min( firstClearanceHandle, rec.U32( 4 ) );
    }

    m_ruleAssociations.reserve( associations->count );

    for( uint32_t index = 0; index < associations->count; ++index )
    {
        const size_t off =
                static_cast<size_t>( associations->physicalOffset )
                + static_cast<size_t>( index ) * ASSOCIATION_SIZE;

        if( !m_cursor.InBounds( off, ASSOCIATION_SIZE ) )
            THROW_IO_ERROR( "Invalid PADS rule-association extent" );

        SDB_RECORD rec = m_sdb.RecordAt( static_cast<uint32_t>( off ) );

        BIN_RULE_ASSOCIATION association;
        association.physicalOffset = off;
        association.ruleKind = rec.U32( 0x00 );
        association.ruleHandle = rec.U32( 0x04 );
        association.forType = rec.U32( 0x08 );
        association.forReference = rec.U32( 0x0C );
        association.againstType = rec.U32( 0x10 );
        association.againstReference = rec.U32( 0x14 );
        association.layer = rec.U32( 0x18 );
        association.forLabel =
                scopeLabel( association.forType, association.forReference );
        association.againstLabel =
                scopeLabel( association.againstType, association.againstReference );

        if( association.forType == NET_SCOPE
            && association.forReference >= 0x17000000 )
        {
            const uint32_t ordinal = association.forReference - 0x17000000;
            auto netIt = m_sec23RecordToNet.find( ordinal );

            if( netIt != m_sec23RecordToNet.end() && netIt->second < m_nets.size() )
                association.forNetName = m_nets[netIt->second].name;
        }

        if( association.ruleKind == CLEARANCE_RULE_KIND
            && clearanceValues && firstClearanceHandle != UINT32_MAX
            && association.ruleHandle >= firstClearanceHandle )
        {
            const uint32_t delta = association.ruleHandle - firstClearanceHandle;

            if( delta % CLEARANCE_VALUE_STRIDE == 0 )
            {
                const uint32_t valueIndex = delta / CLEARANCE_VALUE_STRIDE;

                if( valueIndex < clearanceValues->physicalCount )
                {
                    SDB_RECORD value = m_sdb.RecordAt(
                            clearanceValues->physicalOffset
                            + static_cast<size_t>( valueIndex ) * CLEARANCE_VALUE_STRIDE );

                    association.clearance = value.I32( 12 );
                    association.viaClearance = value.I32( 20 );
                    association.minTrackWidth = value.I32( 144 );
                    association.trackWidth = value.I32( 148 );
                    association.maxTrackWidth = value.I32( 152 );
                    association.hasClearanceValues = true;
                }
            }
        }

        if( association.ruleKind == ROUTING_RULE_KIND )
            association.routingRuleIndex = resolveRoutingRule( association.ruleHandle );

        m_ruleAssociations.push_back( std::move( association ) );
    }
}


void BINARY_PARSER::parseRouteVertices()
{
    // Section 60 identifies via instances and their net/via-definition ordinals. Sections
    // 62-64 store routed copper as 48-byte object descriptors, a layer table, and compressed
    // 12-byte geometry cells; a separate 32-byte header arena carries width, layer, and links.
    const SDB_SECTION* entry60 = getSection( SECTION::Vias );

    if( !entry60 )
        THROW_IO_ERROR( "Missing PADS via controller" );

    if( entry60->count == 0 )
        return;

    std::map<std::string, ROUTE> routes = seedRoutesFromVias( decodeViaLocations() );

    decodeRoutedCopper( routes );

    // Vias seeded from the junction controller are emitted even when the route-object
    // controller is empty, so a board with stitching but no routed copper keeps them.
    for( auto& [netName, route] : routes )
    {
        if( route.tracks.empty() && route.vias.empty() )
            continue;
        m_routes.push_back( std::move( route ) );
    }
}


std::vector<BINARY_PARSER::VIA_LOCATION> BINARY_PARSER::decodeViaLocations()
{
    m_junctionHandleNets.clear();

    const SDB_SECTION* entry60 = getSection( SECTION::Vias );

    if( !entry60 )
        THROW_IO_ERROR( "Missing PADS via controller" );

    if( entry60->stride == 0 )
        THROW_IO_ERROR( "Invalid PADS via-controller stride" );

    uint32_t stride = entry60->stride;

    if( stride < 31 || entry60->physicalCount != entry60->count )
        THROW_IO_ERROR( "Invalid PADS via-controller framing" );

    // Section 60 is a ring rotated left to its X field. Its logical record-grid
    // origin is therefore stride-31 bytes before the directly framed physical range.
    std::vector<size_t> typeBytes;
    const size_t        ringRotation = stride - 31;

    if( entry60->physicalOffset >= ringRotation
        && m_cursor.InBounds( entry60->physicalOffset, entry60->physicalBytes ) )
    {
        const size_t base = entry60->physicalOffset - ringRotation;

        for( uint32_t rec = 0; rec < entry60->physicalCount; ++rec )
            typeBytes.push_back( base + static_cast<size_t>( rec ) * stride + stride - 4 );

        logResolvedBase( 60, "physicalRing", base, entry60->physicalOffset );
    }

    // A nonempty controller must have one directly framed physical record per directory item.
    if( typeBytes.empty() )
        THROW_IO_ERROR( "Invalid PADS via-controller extent" );

    const std::map<uint32_t, size_t> junctionNets = parseRouteJunctionNets();

    for( size_t junction = 0; junction < typeBytes.size(); ++junction )
    {
        auto netIt = junctionNets.find( static_cast<uint32_t>( junction ) );

        if( netIt == junctionNets.end() )
            continue;
        if( netIt->second >= m_nets.size() || typeBytes[junction] < 27 )
            THROW_IO_ERROR( "Invalid PADS route-junction net mapping" );

        const size_t typeByte = typeBytes[junction];
        uint32_t     objectHandle = m_cursor.U32At( typeByte - 19 );

        if( objectHandle != 0 )
            m_junctionHandleNets[objectHandle].insert( netIt->second );
    }

    std::vector<VIA_LOCATION> viaLocations;

    for( size_t junction = 0; junction < typeBytes.size(); ++junction )
    {
        size_t  typeByte = typeBytes[junction];
        uint8_t type = m_cursor.U8At( typeByte );
        bool    isVia = type == VIA_TYPE && viaRecordValid( m_cursor, typeByte );

        if( !isVia )
            continue;
        if( typeByte < 27 || !m_cursor.InBounds( typeByte - 27, 8 ) )
            continue;
        int32_t vx = m_cursor.I32At( typeByte - 27 );
        int32_t vy = m_cursor.I32At( typeByte - 23 );

        std::string netName;
        uint32_t    netIdx = m_cursor.U16At( typeByte + 1 );
        auto        it = m_sec23IndexToNet.find( netIdx );
        auto        relationshipIt = junctionNets.find( static_cast<uint32_t>( junction ) );

        if( relationshipIt != junctionNets.end() && relationshipIt->second < m_nets.size() )
        {
            netName = m_nets[relationshipIt->second].name;
        }
        else if( it != m_sec23IndexToNet.end() )
        {
            netName = it->second;
        }

        VIA_LOCATION via;
        via.x = vx;
        via.y = vy;
        via.netName = std::move( netName );
        via.viaIndex = m_cursor.U8At( typeByte - 3 );
        via.attributeHandle = m_cursor.U32At( typeByte + 9 );
        via.relationshipNet = relationshipIt != junctionNets.end();
        viaLocations.push_back( std::move( via ) );
    }

    // Resolve PADS attribute-definition names directly from the serialized
    // post-layer "Strings" controller.  The descriptor is:
    //
    //   u8  nameLength = 7
    //   char "Strings"[7]
    //   u32 version
    //   u32 count
    //   u32 sentinel
    //   u32 tableBytes
    //   u32 tableVirtualBase
    //   repeated count times: { u32 reserved, u32 charVirtual }
    //
    // The character heap follows the fixed table physically.  Its virtual base
    // is stored 12 bytes after the table end.  Each character record starts with
    // { u16 allocatedBytes, u16 usedBytes } followed by allocatedBytes payload.
    //
    // Attribute-definition records are 0x44 bytes and carry a direct Strings
    // table pointer at +0x00.  Controlled PADS saves show the hierarchical
    // system attribute CAM.Solder mask.Adjust as three consecutive records:
    //
    //   CAM          record
    //   Solder mask  record
    //   Adjust       record
    //
    // with the value class joining Solder mask +0x30 to Adjust +0x10.
    auto resolvePadsViaAttributeName =
            [&]( uint32_t aValueClass ) -> std::string
    {
        constexpr size_t DEF_BYTES = 0x44;

        static constexpr char STRINGS_NAME[] = "Strings";
        size_t stringsName = std::string::npos;

        for( size_t offset = 1;
             offset + sizeof( STRINGS_NAME ) - 1 + 27 <= m_data.size();
             ++offset )
        {
            if( m_data[offset - 1] != sizeof( STRINGS_NAME ) - 1 )
                continue;

            if( std::equal( std::begin( STRINGS_NAME ),
                            std::end( STRINGS_NAME ) - 1,
                            m_data.begin() + static_cast<std::ptrdiff_t>( offset ) ) )
            {
                stringsName = offset;
                break;
            }
        }

        if( stringsName == std::string::npos )
            return {};

        const size_t descriptor = stringsName + sizeof( STRINGS_NAME ) - 1;

        if( descriptor + 20 > m_data.size() )
            return {};

        const uint32_t version = m_cursor.U32At( descriptor + 0x00 );
        const uint32_t count = m_cursor.U32At( descriptor + 0x04 );
        const uint32_t sentinel = m_cursor.U32At( descriptor + 0x08 );
        const uint32_t tableBytes = m_cursor.U32At( descriptor + 0x0c );
        const uint32_t tableVirtualBase = m_cursor.U32At( descriptor + 0x10 );

        if( version != 1 || sentinel != 0xFFFFFFFFU
            || tableBytes != static_cast<uint64_t>( count ) * 8 )
        {
            return {};
        }

        const size_t tablePhysical = descriptor + 0x14;
        const size_t tableEnd = tablePhysical + tableBytes;

        if( tableEnd + 16 > m_data.size() )
            return {};

        const uint32_t charVirtualBase = m_cursor.U32At( tableEnd + 0x0c );
        const size_t charPhysicalBase = tableEnd;

        auto stringAt = [&]( uint32_t aStringPointer ) -> std::string
        {
            if( aStringPointer < tableVirtualBase
                || ( aStringPointer - tableVirtualBase ) % 8 != 0 )
            {
                return {};
            }

            const uint32_t index = ( aStringPointer - tableVirtualBase ) / 8;

            if( index >= count )
                return {};

            const size_t entry = tablePhysical + static_cast<size_t>( index ) * 8;

            if( entry + 8 > tableEnd )
                return {};

            const uint32_t charVirtual = m_cursor.U32At( entry + 4 );

            if( charVirtual < charVirtualBase )
                return {};

            const size_t charPhysical =
                    charPhysicalBase + static_cast<size_t>( charVirtual - charVirtualBase );

            if( charPhysical + 4 > m_data.size() )
                return {};

            const uint16_t allocated = m_cursor.U16At( charPhysical + 0 );
            const uint16_t used = m_cursor.U16At( charPhysical + 2 );

            if( used > allocated || charPhysical + 4 + allocated > m_data.size() )
                return {};

            std::string text;
            text.reserve( used );

            for( uint16_t i = 0; i < used; ++i )
            {
                char c = static_cast<char>( m_cursor.U8At( charPhysical + 4 + i ) );

                if( c == '\0' )
                    break;

                text.push_back( c );
            }

            return text;
        };

        // Scan bytewise because the post-layer DB is not guaranteed to start on
        // a 4-byte file boundary.  The relation checks are the discriminator;
        // the strings alone do not select the definition.
        for( size_t cam = 0; cam + DEF_BYTES * 3 <= m_data.size(); ++cam )
        {
            if( stringAt( m_cursor.U32At( cam ) ) != "CAM" )
                continue;

            const size_t solder = cam + DEF_BYTES;
            const size_t adjust = solder + DEF_BYTES;

            if( stringAt( m_cursor.U32At( solder ) ) != "Solder mask"
                || stringAt( m_cursor.U32At( adjust ) ) != "Adjust" )
            {
                continue;
            }

            if( m_cursor.U32At( solder + 0x30 ) != aValueClass
                || m_cursor.U32At( adjust + 0x10 ) != aValueClass )
            {
                continue;
            }

            return "CAM.Solder mask.Adjust";
        }

        return {};
    };

    // PADS multi-attribute local graph v3.
    //
    // Section-60 T+9 points at a per-object root. root +0x10 is the local
    // attribute count and root +0x0c points at the first top-level attribute
    // node. Top-level siblings form a circular intrusive list through the
    // +0x20/+0x24 handle. Within one hierarchical attribute, +0x0c walks
    // toward the next name component.
    //
    // Keep every value-bearing node in the chain.  Controlled saves show that
    // a single local branch may contain several custom attributes plus a known
    // built-in attribute; stopping at the first/last node loses real values.
    constexpr size_t PADS_ATTR_NODE_BYTES = 0x44;
    constexpr size_t PADS_ATTR_MAX_CHAIN = 32;
    std::map<uint32_t, size_t> strictAttributeNodes;
    std::vector<size_t> attributeNodeOffsets;
    size_t attributeGraphEnd = 0;
    bool hasViaAttributes = false;

    for( const VIA_LOCATION& via : viaLocations )
        hasViaAttributes = hasViaAttributes || via.attributeHandle != 0;

    if( hasViaAttributes )
    {
        for( size_t offset = 0; offset + PADS_ATTR_NODE_BYTES <= m_data.size(); ++offset )
        {
            const uint32_t objectHandle = m_cursor.U32At( offset + 0x00 );
            const uint32_t siblingHandle = m_cursor.U32At( offset + 0x20 );

            if( objectHandle == 0 || siblingHandle == 0
                || m_cursor.U32At( offset + 0x04 ) != objectHandle
                || m_cursor.U32At( offset + 0x24 ) != siblingHandle )
            {
                continue;
            }

            bool sameDomain = false;

            for( const VIA_LOCATION& via : viaLocations )
            {
                if( via.attributeHandle != 0
                    && ( objectHandle & 0xFF000000U )
                       == ( via.attributeHandle & 0xFF000000U ) )
                {
                    sameDomain = true;
                    break;
                }
            }

            if( !sameDomain )
                continue;

            attributeNodeOffsets.push_back( offset );
            attributeGraphEnd = std::max( attributeGraphEnd,
                                          offset + PADS_ATTR_NODE_BYTES );

            if( objectHandle == siblingHandle )
                strictAttributeNodes.try_emplace( objectHandle, offset );
        }

        auto strictNodeOffset = [&]( uint32_t aHandle ) -> std::optional<size_t>
        {
            auto it = strictAttributeNodes.find( aHandle );
            return it == strictAttributeNodes.end() ? std::nullopt
                                                    : std::optional<size_t>( it->second );
        };

        // PADS custom attribute-name resolver v1.
    //
    // Keep this independent from the built-in post-layer Strings resolver above.
    // Controlled PADS saves show that custom attribute names use the legacy
    // DBC_StringCtl allocator:
    //
    //   DBD_StringHdr runtime address
    //       -> saved_string_data_handle
    //       -> capacity-framed DBD_StringData slot
    //
    // Serialized allocator pages omit the 16-byte runtime page header. Therefore
    // a serialized payload byte at physical (page + 12 + N) corresponds to the
    // runtime address (saved_page_base + 16 + N).
    //
    // Two custom-definition layouts are currently proven:
    //
    //   A) board-scale PADS 2007:
    //        name-record +0x18 == attribute graph identity
    //        name-record +0x00 == DBD_StringHdr runtime handle
    //
    //   B) controlled Pluto/Paperino test:
    //        definition +0x20 == valueClass
    //        definition +0x00 == DBD_StringHdr runtime handle
    //
    // Try A first because it joins the local graph directly; B is a conservative
    // fallback. Ambiguous matches deliberately return empty.
    struct CUSTOM_STRING_PAGE
    {
        uint32_t savedBase = 0;
        size_t   payload = 0;
        size_t   payloadBytes = 0;
    };

    std::vector<CUSTOM_STRING_PAGE> customHeaderPages;
    std::vector<CUSTOM_STRING_PAGE> customDataPages;

    for( size_t off = 0; off + 12 <= m_data.size(); ++off )
    {
        const uint32_t allocation = m_cursor.U32At( off + 0x00 );
        const uint32_t payloadBytes = m_cursor.U32At( off + 0x04 );
        const uint32_t savedBase = m_cursor.U32At( off + 0x08 );

        if( ( savedBase & 0xFFFFU ) != 0 || payloadBytes > 0xFFF0U
            || off + 12 + static_cast<size_t>( payloadBytes ) > m_data.size() )
        {
            continue;
        }

        if( allocation == 0xFFFFFFFFU && payloadBytes != 0
            && ( payloadBytes % 8 ) == 0 )
        {
            customHeaderPages.push_back( { savedBase, off + 12, payloadBytes } );
        }
        else if( allocation == 0x00010000U && payloadBytes != 0 )
        {
            customDataPages.push_back( { savedBase, off + 12, payloadBytes } );
        }
    }

    auto customStringDataAt =
            [&]( uint32_t aDataHandle ) -> std::string
    {
        for( const CUSTOM_STRING_PAGE& page : customDataPages )
        {
            const uint64_t runtimePayload = static_cast<uint64_t>( page.savedBase ) + 16U;

            if( aDataHandle < runtimePayload )
                continue;

            const uint64_t delta = static_cast<uint64_t>( aDataHandle ) - runtimePayload;

            if( delta + 4 > page.payloadBytes )
                continue;

            const size_t slot = page.payload + static_cast<size_t>( delta );
            const uint16_t capacity = m_cursor.U16At( slot + 0x00 );
            const uint16_t used = m_cursor.U16At( slot + 0x02 );

            if( capacity == 0 || used == 0xFFFFU || used == 0 || used > capacity
                || static_cast<uint64_t>( delta ) + 4U + capacity > page.payloadBytes )
            {
                continue;
            }

            std::string text;
            text.reserve( used );
            bool terminated = false;

            for( uint16_t i = 0; i < used; ++i )
            {
                const uint8_t raw = m_cursor.U8At( slot + 4 + i );

                if( raw == 0 )
                {
                    terminated = true;
                    break;
                }

                if( raw < 0x20 || raw > 0x7E )
                {
                    text.clear();
                    break;
                }

                text.push_back( static_cast<char>( raw ) );
            }

            if( terminated && !text.empty() )
                return text;
        }

        return {};
    };

    std::map<uint32_t, std::string> customStringByHeaderHandle;

    for( const CUSTOM_STRING_PAGE& page : customHeaderPages )
    {
        for( size_t rel = 0; rel + 8 <= page.payloadBytes; rel += 8 )
        {
            const uint32_t dataHandle = m_cursor.U32At( page.payload + rel + 0x04 );
            const std::string text = customStringDataAt( dataHandle );

            if( text.empty() )
                continue;

            const uint64_t runtimeHandle64 = static_cast<uint64_t>( page.savedBase ) + 16U + rel;

            if( runtimeHandle64 > 0xFFFFFFFFULL )
                continue;

            const uint32_t runtimeHandle = static_cast<uint32_t>( runtimeHandle64 );
            auto [it, inserted] = customStringByHeaderHandle.emplace( runtimeHandle, text );

            if( !inserted && it->second != text )
                it->second.clear();
        }
    }

    auto resolvePadsCustomAttributeName =
            [&]( size_t aNodeOffset, uint32_t aValueClass ) -> std::string
    {
        constexpr size_t DEF_BYTES = 0x44;

        if( aNodeOffset + DEF_BYTES > m_data.size() )
            return {};

        const uint32_t identity20 = m_cursor.U32At( aNodeOffset + 0x20 );
        const uint32_t identity24 = m_cursor.U32At( aNodeOffset + 0x24 );

        auto uniqueNameForField =
                [&]( size_t aFieldOffset, uint32_t aNeedle ) -> std::string
        {
            if( aNeedle == 0 )
                return {};

            std::string found;

            for( size_t off = 0; off + DEF_BYTES <= m_data.size(); ++off )
            {
                if( m_cursor.U32At( off + aFieldOffset ) != aNeedle )
                    continue;

                const uint32_t nameHeader = m_cursor.U32At( off + 0x00 );
                auto it = customStringByHeaderHandle.find( nameHeader );

                if( it == customStringByHeaderHandle.end() || it->second.empty() )
                    continue;

                if( found.empty() )
                    found = it->second;
                else if( found != it->second )
                    return {};
            }

            return found;
        };

        std::string name = uniqueNameForField( 0x18, identity20 );

        if( name.empty() && identity24 != identity20 )
            name = uniqueNameForField( 0x18, identity24 );

        if( !name.empty() )
            return name;

        return uniqueNameForField( 0x20, aValueClass );
    };

    // PADS first-level sibling-list identity repair v2.
        //
        // First-level local attributes do not use +0x00 as their own identity:
        //
        //   +0x20/+0x24 : this sibling's list identity
        //   +0x00       : next sibling's list identity
        //   +0x04       : previous sibling's list identity
        //   +0x08       : owning VIA attribute-root handle
        //
        // root +0x0c names the first +0x20 identity and root +0x10 gives
        // the number of first-level branches.
        auto siblingNodeOffset =
                [&]( uint32_t aSiblingHandle,
                     uint32_t aRootHandle ) -> std::optional<size_t>
        {
            std::optional<size_t> found;

            // First-level sibling records are NOT guaranteed to pass the
            // strict attributeNodeOffsets filter (+0x00/+0x04 identity).
            // Scan the physical graph region directly, as in the validated
            // sibling-list implementation.
            for( size_t offset = 0;
                 offset + PADS_ATTR_NODE_BYTES <= attributeGraphEnd;
                 ++offset )
            {
                if( m_cursor.U32At( offset + 0x08 ) != aRootHandle
                    || m_cursor.U32At( offset + 0x20 ) != aSiblingHandle
                    || m_cursor.U32At( offset + 0x24 ) != aSiblingHandle )
                {
                    continue;
                }

                if( found )
                    return {};

                found = offset;
            }

            return found;
        };

        for( VIA_LOCATION& via : viaLocations )
        {
            if( via.attributeHandle == 0 )
                continue;

            std::optional<size_t> rootNode = strictNodeOffset( via.attributeHandle );

            if( !rootNode )
                continue;

            const uint32_t attributeCount = m_cursor.U32At( *rootNode + 0x10 );
            uint32_t attributeHandle = m_cursor.U32At( *rootNode + 0x0c );

            if( attributeCount == 0 || attributeCount > 1024 || attributeHandle == 0 )
                continue;

            std::set<uint32_t> seenAttributes;

            for( uint32_t ordinal = 0; ordinal < attributeCount; ++ordinal )
            {
                if( !seenAttributes.insert( attributeHandle ).second )
                    break;

                std::optional<size_t> firstNode =
                        siblingNodeOffset( attributeHandle, via.attributeHandle );

                if( !firstNode )
                    break;

                // +0x20/+0x24 identify THIS first-level sibling.
                // +0x00 is the NEXT sibling identity.
                const uint32_t nextSiblingHandle =
                        m_cursor.U32At( *firstNode + 0x00 );

                // PADS recursive local-attribute child walker v5.
                //
                // A local-attribute node with +0x10 != 0 is a container whose
                // +0x0c names the first child-list identity.  Its children use
                // the same intrusive-list convention as top-level siblings:
                //
                //   child +0x20/+0x24 : own list identity
                //   child +0x00       : next child identity
                //   child +0x08       : parent node's own list identity
                //
                // This matters for custom hierarchical definitions.  On the
                // controlled board the TEST container has two terminal children;
                // treating TEST itself as a value and following only one child
                // loses one real attribute.
                //
                // Built-in definition classes are different: the generic name
                // resolver can already identify the complete semantic name on an
                // intermediate node (CAM.Solder mask.Adjust).  When that happens
                // publish that node and stop descending that branch.
                std::set<size_t> seenTreeNodes;
                std::set<uint32_t> seenValuePointers;

                // PADS custom first-child inherited value pointer v6.
                //
                // Direct binary/ASCII comparison shows that an unresolved
                // custom container serializes the value of its FIRST terminal
                // child in the container's own +0x3c field.  The child's +0x3c
                // may point at an empty/stale value record.
                //
                // Carry that pointer only to the first child.  Sibling children
                // keep their own serialized pointer; their separate tail/boundary
                // behaviour is handled independently.
                std::function<void( size_t, size_t,
                                    std::optional<uint32_t> )>
                        visitAttributeNode;

                visitAttributeNode =
                        [&]( size_t aNodeOffset, size_t aDepth,
                             std::optional<uint32_t> aInheritedValuePointer )
                {
                    if( aDepth >= PADS_ATTR_MAX_CHAIN
                        || !seenTreeNodes.insert( aNodeOffset ).second )
                    {
                        return;
                    }

                    const uint32_t valueClass =
                            m_cursor.U32At( aNodeOffset + 0x1c );
                    const uint32_t valuePointer =
                            m_cursor.U32At( aNodeOffset + 0x3c );
                    std::string attributeName =
                            resolvePadsViaAttributeName( valueClass );

                    if( attributeName.empty() )
                        attributeName = resolvePadsCustomAttributeName( aNodeOffset,
                                                                        valueClass );

                    // A resolved built-in class names the complete semantic
                    // attribute even if the physical node has children.
                    if( !attributeName.empty() )
                    {
                        if( valuePointer != 0
                            && seenValuePointers.insert( valuePointer ).second )
                        {
                            VIA_ATTRIBUTE_REF attribute;
                            attribute.valueClass = valueClass;
                            attribute.valuePointer = valuePointer;
                            attribute.name = attributeName;
                            attribute.nameDepth = aDepth + 1;
                            attribute.graphNodeOffset = aNodeOffset;
                            via.attributes.push_back( std::move( attribute ) );
                        }

                        return;
                    }

                    const uint32_t childCount =
                            m_cursor.U32At( aNodeOffset + 0x10 );
                    const uint32_t firstChildIdentity =
                            m_cursor.U32At( aNodeOffset + 0x0c );
                    const uint32_t parentIdentity =
                            m_cursor.U32At( aNodeOffset + 0x20 );

                    if( childCount != 0 && childCount <= 1024
                        && firstChildIdentity != 0
                        && parentIdentity != 0 )
                    {
                        uint32_t childIdentity = firstChildIdentity;
                        std::set<uint32_t> seenChildren;

                        for( uint32_t childOrdinal = 0;
                             childOrdinal < childCount;
                             ++childOrdinal )
                        {
                            if( !seenChildren.insert( childIdentity ).second )
                                break;

                            std::optional<size_t> childNode =
                                    siblingNodeOffset( childIdentity,
                                                       parentIdentity );

                            if( !childNode )
                                break;

                            const uint32_t nextChildIdentity =
                                    m_cursor.U32At( *childNode + 0x00 );

                            // Only the first child inherits the unresolved
                            // container value pointer.
                            std::optional<uint32_t> inheritedPointer;

                            if( childOrdinal == 0 && attributeName.empty()
                                && valuePointer != 0 )
                            {
                                inheritedPointer = valuePointer;
                            }

                            visitAttributeNode( *childNode, aDepth + 1,
                                                inheritedPointer );
                            childIdentity = nextChildIdentity;
                        }

                        return;
                    }

                    // Unresolved terminal nodes are the custom attribute leaves.
                    // Their names and, for some types, corrected value pointers
                    // are resolved in the later custom-definition/value passes.
                    const uint32_t effectiveValuePointer =
                            aInheritedValuePointer.value_or( valuePointer );

                    if( valueClass != 0 && effectiveValuePointer != 0
                        && seenValuePointers.insert( effectiveValuePointer ).second )
                    {
                        VIA_ATTRIBUTE_REF attribute;
                        attribute.valueClass = valueClass;
                        attribute.valuePointer = effectiveValuePointer;
                        attribute.nameDepth = aDepth + 1;
                        attribute.graphNodeOffset = aNodeOffset;
                        attribute.inheritedValuePointer =
                                aInheritedValuePointer.has_value();
                        via.attributes.push_back( std::move( attribute ) );
                    }
                };

                visitAttributeNode( *firstNode, 0, std::nullopt );
                attributeHandle = nextSiblingHandle;
            }
        }
    }

    // PADS local-attribute value records are 24 bytes:
    //   +0x04 == 0x80000000, +0x08 == 0, +0x0c == type.
    // QUANTITY (0x68) stores an IEEE-754 double at +0x10 in SI units.
    //
    // Multi-attribute saves may insert extra tables between the graph and the
    // physical value records. First validate the legacy graph-end relocation;
    // otherwise derive a unique relocation from all resolved QUANTITY pointers
    // and all structurally valid QUANTITY records. No relocation is hardcoded.
    constexpr size_t PADS_ATTR_VALUE_SEPARATOR_BYTES = 12;
    constexpr size_t PADS_ATTR_VALUE_BYTES = 24;
    constexpr uint32_t PADS_ATTR_VALUE_ACTIVE = 0x80000000;
    constexpr uint32_t PADS_ATTR_VALUE_BOOLEAN = 0x65;
    constexpr uint32_t PADS_ATTR_VALUE_INTEGER = 0x66;
    constexpr uint32_t PADS_ATTR_VALUE_QUANTITY = 0x68;
    auto isQuantityRecord = [&]( size_t aOffset ) -> bool
    {
        if( aOffset + PADS_ATTR_VALUE_BYTES > m_data.size()
            || m_cursor.U32At( aOffset + 0x04 ) != PADS_ATTR_VALUE_ACTIVE
            || m_cursor.U32At( aOffset + 0x08 ) != 0
            || m_cursor.U32At( aOffset + 0x0c ) != PADS_ATTR_VALUE_QUANTITY )
        {
            return false;
        }

        uint64_t bits = 0;

        for( size_t byte = 0; byte < sizeof( bits ); ++byte )
            bits |= static_cast<uint64_t>( m_cursor.U8At( aOffset + 0x10 + byte ) )
                    << ( byte * 8 );

        double quantity = 0.0;
        std::memcpy( &quantity, &bits, sizeof( quantity ) );
        return std::isfinite( quantity );
    };

    std::vector<uint32_t> quantityPointers;

    for( const VIA_LOCATION& via : viaLocations )
    {
        for( const VIA_ATTRIBUTE_REF& attribute : via.attributes )
        {
            if( attribute.name == "CAM.Solder mask.Adjust"
                && attribute.valuePointer != 0 )
            {
                quantityPointers.push_back( attribute.valuePointer );
            }
        }
    }

    std::optional<uint32_t> valueRelocation;

    if( !quantityPointers.empty() && attributeGraphEnd != 0 )
    {
        const uint32_t virtualBase =
                *std::min_element( quantityPointers.begin(), quantityPointers.end() );
        const size_t physicalBase =
                attributeGraphEnd + PADS_ATTR_VALUE_SEPARATOR_BYTES;

        if( virtualBase >= physicalBase )
        {
            const uint32_t legacyRelocation =
                    virtualBase - static_cast<uint32_t>( physicalBase );
            bool valid = true;

            for( uint32_t pointer : quantityPointers )
            {
                if( pointer < legacyRelocation
                    || !isQuantityRecord(
                            static_cast<size_t>( pointer - legacyRelocation ) ) )
                {
                    valid = false;
                    break;
                }
            }

            if( valid )
                valueRelocation = legacyRelocation;
        }
    }

    // PADS value-pool relocation corroboration v3.
    //
    // Matching only the known CAM QUANTITY pointers is insufficient: this board
    // contains many valid QUANTITY records whose spacing accidentally matches
    // the two controlled vias, producing several false relocations.  The true
    // relocation is shared by the complete post-layer attribute graph, so score
    // every candidate against all graph value pointers.  A correct relocation
    // maps far more pointers onto structurally valid value records than a false
    // candidate does.
    //
    // Observed value-record tags in the controlled board are:
    //   0x68       QUANTITY
    //   0x6c       FREETEXT/TEXT
    //   0xffffffff empty/sentinel value slot
    // Other active tags remain acceptable for scoring; the structural framing
    // (+0x04 active, +0x08 zero) is the primary discriminator.
    if( !valueRelocation && !quantityPointers.empty() )
    {
        std::vector<size_t> quantityRecords;

        for( size_t offset = 0;
             offset + PADS_ATTR_VALUE_BYTES <= m_data.size();
             ++offset )
        {
            if( isQuantityRecord( offset ) )
                quantityRecords.push_back( offset );
        }

        std::set<uint32_t> candidates;
        const uint32_t firstPointer = quantityPointers.front();

        for( size_t offset : quantityRecords )
        {
            if( firstPointer >= offset )
                candidates.insert( firstPointer - static_cast<uint32_t>( offset ) );
        }

        for( size_t i = 1; i < quantityPointers.size() && !candidates.empty(); ++i )
        {
            std::set<uint32_t> surviving;

            for( uint32_t candidate : candidates )
            {
                const uint32_t pointer = quantityPointers[i];

                if( pointer >= candidate
                    && isQuantityRecord(
                            static_cast<size_t>( pointer - candidate ) ) )
                {
                    surviving.insert( candidate );
                }
            }

            candidates.swap( surviving );
        }

        std::vector<uint32_t> graphValuePointers;
        graphValuePointers.reserve( attributeNodeOffsets.size() );

        for( size_t nodeOffset : attributeNodeOffsets )
        {
            const uint32_t pointer = m_cursor.U32At( nodeOffset + 0x3c );

            if( pointer != 0 )
                graphValuePointers.push_back( pointer );
        }

        size_t bestScore = 0;
        std::optional<uint32_t> bestCandidate;
        bool tied = false;

        for( uint32_t candidate : candidates )
        {
            size_t score = 0;

            for( uint32_t pointer : graphValuePointers )
            {
                if( pointer < candidate )
                    continue;

                const size_t valueOffset =
                        static_cast<size_t>( pointer - candidate );

                if( valueOffset + PADS_ATTR_VALUE_BYTES > m_data.size() )
                    continue;

                if( m_cursor.U32At( valueOffset + 0x04 ) == PADS_ATTR_VALUE_ACTIVE
                    && m_cursor.U32At( valueOffset + 0x08 ) == 0 )
                {
                    ++score;
                }
            }

            if( !bestCandidate || score > bestScore )
            {
                bestCandidate = candidate;
                bestScore = score;
                tied = false;
            }
            else if( score == bestScore )
            {
                tied = true;
            }
        }

        if( bestCandidate && bestScore != 0 && !tied )
            valueRelocation = *bestCandidate;
    }

    // PADS custom single/root-first chain fix v1.
    //
    // Some custom attribute instances do not carry their own local
    // identity->name record. Reuse a name from another instance only when
    // this same parsed file establishes one unique custom valueClass->name
    // mapping. Built-in classes are excluded by the built-in resolver.
    std::map<uint32_t, std::string> uniqueCustomNameByClass;
    std::set<uint32_t> ambiguousCustomNameClasses;

    for( const VIA_LOCATION& via : viaLocations )
    {
        for( const VIA_ATTRIBUTE_REF& attribute : via.attributes )
        {
            if( attribute.valueClass == 0 || attribute.name.empty()
                || !resolvePadsViaAttributeName( attribute.valueClass ).empty() )
            {
                continue;
            }

            auto [it, inserted] =
                    uniqueCustomNameByClass.emplace( attribute.valueClass,
                                                     attribute.name );

            if( !inserted && it->second != attribute.name )
                ambiguousCustomNameClasses.insert( attribute.valueClass );
        }
    }

    for( uint32_t valueClass : ambiguousCustomNameClasses )
        uniqueCustomNameByClass.erase( valueClass );

    for( VIA_LOCATION& via : viaLocations )
    {
        for( VIA_ATTRIBUTE_REF& attribute : via.attributes )
        {
            if( !attribute.name.empty() || attribute.valueClass == 0 )
                continue;

            auto it = uniqueCustomNameByClass.find( attribute.valueClass );

            if( it != uniqueCustomNameByClass.end() )
                attribute.name = it->second;
        }
    }

    // PADS custom terminal value-pointer lag fix v2.
    //
    // Direct navigation of the synchronized binary/ASCII pair establishes
    // one physical serialization rule for active custom VIA terminal leaves:
    //
    //   - a hierarchical FIRST child stores its value in the parent container
    //     +0x3c field (already handled by v6 and marked inheritedValuePointer);
    //
    //   - every other custom terminal leaf stores in its own +0x3c field the
    //     value that belongs to the NEXT physical custom terminal leaf.
    //
    // Therefore a non-inherited custom leaf owns the +0x3c pointer of the
    // immediately preceding physical active custom terminal leaf.
    //
    // No graph rescans are needed here: graphNodeOffset was captured while
    // walking the graph, so sorting the active custom VIA leaves is O(n log n)
    // in the number of VIA attributes, not in the binary size.
    constexpr uint32_t PADS_ATTR_VALUE_LIST = 0x6a;
    constexpr uint32_t PADS_ATTR_VALUE_FREETEXT = 0x6c;

    auto customValueType = [&]( uint32_t aPointer ) -> std::optional<uint32_t>
        {
            if( !valueRelocation || aPointer < *valueRelocation )
                return {};

            const size_t valueOffset =
                    static_cast<size_t>( aPointer - *valueRelocation );

            if( valueOffset + PADS_ATTR_VALUE_BYTES > m_data.size()
                || m_cursor.U32At( valueOffset + 0x04 ) != PADS_ATTR_VALUE_ACTIVE
                || m_cursor.U32At( valueOffset + 0x08 ) != 0 )
            {
                return {};
            }

            const uint32_t type = m_cursor.U32At( valueOffset + 0x0c );

            if( type != PADS_ATTR_VALUE_BOOLEAN
                && type != PADS_ATTR_VALUE_INTEGER
                && type != PADS_ATTR_VALUE_QUANTITY
                && type != PADS_ATTR_VALUE_LIST
                && type != PADS_ATTR_VALUE_FREETEXT )
            {
                return {};
            }

            return type;
        };

    if( valueRelocation )
    {


        std::map<size_t, VIA_ATTRIBUTE_REF*> activeCustomLeaves;

        for( VIA_LOCATION& via : viaLocations )
        {
            for( VIA_ATTRIBUTE_REF& attribute : via.attributes )
            {
                // Custom names are now resolved before this pass, so
                // attribute.name.empty() no longer distinguishes custom from
                // built-in attributes.  Ask the built-in resolver directly.
                if( attribute.valueClass == 0
                    || attribute.graphNodeOffset == 0
                    || !resolvePadsViaAttributeName( attribute.valueClass ).empty() )
                {
                    continue;
                }

                activeCustomLeaves.emplace( attribute.graphNodeOffset,
                                            &attribute );
            }
        }

        uint32_t previousSerializedPointer = 0;

        for( const auto& [nodeOffset, attribute] : activeCustomLeaves )
        {
            const uint32_t serializedPointer =
                    m_cursor.U32At( nodeOffset + 0x3c );

            // v6 already supplied the correct parent-container pointer for
            // hierarchical first children.  They still participate in the
            // physical lag chain via their own serialized +0x3c pointer.
            if( !attribute->inheritedValuePointer
                && previousSerializedPointer != 0
                && customValueType( previousSerializedPointer ) )
            {
                attribute->valuePointer = previousSerializedPointer;
            }

            previousSerializedPointer = serializedPointer;
        }


        // When the FIRST top-level attribute of a root is itself a custom
        // terminal leaf, the lag chain starts in the root container:
        //
        //   root +0x3c    -> value of first custom leaf
        //   leaf[0]+0x3c  -> value of second custom leaf
        //   leaf[1]+0x3c  -> value of third custom leaf
        //
        // Mixed roots whose first top-level attribute is built-in (CAM) are
        // deliberately left to the existing lag-v2 logic above.
        for( VIA_LOCATION& via : viaLocations )
        {
            if( via.attributeHandle == 0 )
                continue;

            std::optional<size_t> rootRecord;

            for( size_t off = 0;
                 off + PADS_ATTR_NODE_BYTES <= attributeGraphEnd;
                 ++off )
            {
                if( m_cursor.U32At( off + 0x00 ) != via.attributeHandle
                    || m_cursor.U32At( off + 0x04 ) != via.attributeHandle
                    || m_cursor.U32At( off + 0x08 ) != 0
                    || m_cursor.U32At( off + 0x14 ) != via.attributeHandle
                    || m_cursor.U32At( off + 0x18 ) != via.attributeHandle
                    || m_cursor.U32At( off + 0x20 ) != via.attributeHandle
                    || m_cursor.U32At( off + 0x24 ) != via.attributeHandle )
                {
                    continue;
                }

                if( rootRecord )
                {
                    rootRecord.reset();
                    break;
                }

                rootRecord = off;
            }

            if( !rootRecord )
                continue;

            const uint32_t firstIdentity =
                    m_cursor.U32At( *rootRecord + 0x0c );
            uint32_t previousPointer =
                    m_cursor.U32At( *rootRecord + 0x3c );

            std::vector<VIA_ATTRIBUTE_REF*> rootCustomLeaves;

            for( VIA_ATTRIBUTE_REF& attribute : via.attributes )
            {
                if( attribute.valueClass == 0
                    || attribute.graphNodeOffset == 0
                    || !resolvePadsViaAttributeName( attribute.valueClass ).empty() )
                {
                    continue;
                }

                rootCustomLeaves.push_back( &attribute );
            }

            std::sort( rootCustomLeaves.begin(), rootCustomLeaves.end(),
                       []( const VIA_ATTRIBUTE_REF* a,
                           const VIA_ATTRIBUTE_REF* b )
                       {
                           return a->graphNodeOffset < b->graphNodeOffset;
                       } );

            if( rootCustomLeaves.empty() )
                continue;

            const uint32_t firstNodeIdentity =
                    m_cursor.U32At( rootCustomLeaves.front()->graphNodeOffset + 0x20 );

            if( firstIdentity != firstNodeIdentity )
                continue;

            for( VIA_ATTRIBUTE_REF* attribute : rootCustomLeaves )
            {
                if( previousPointer == 0 || !customValueType( previousPointer ) )
                    break;

                attribute->valuePointer = previousPointer;
                previousPointer =
                        m_cursor.U32At( attribute->graphNodeOffset + 0x3c );
            }
        }
    }

    // Keep the validated v3 QUANTITY path isolated.  FREETEXT is
    // decoded afterwards and cannot influence relocation discovery or CAM state.
    if( valueRelocation )
    {
        for( VIA_LOCATION& via : viaLocations )
        {
            for( VIA_ATTRIBUTE_REF& attribute : via.attributes )
            {
                // PADS generic QUANTITY decode v1.
                //
                // The value record itself carries the semantic type tag 0x68,
                // so QUANTITY decoding must not depend on one built-in
                // attribute name such as CAM.Solder mask.Adjust. Custom
                // attributes use the same value-record format.
                if( attribute.valuePointer < *valueRelocation )
                    continue;

                const size_t valueOffset =
                        static_cast<size_t>( attribute.valuePointer - *valueRelocation );

                if( !isQuantityRecord( valueOffset ) )
                    continue;

                uint64_t bits = 0;

                for( size_t byte = 0; byte < sizeof( bits ); ++byte )
                    bits |= static_cast<uint64_t>(
                                    m_cursor.U8At( valueOffset + 0x10 + byte ) )
                            << ( byte * 8 );

                double quantity = 0.0;
                std::memcpy( &quantity, &bits, sizeof( quantity ) );
                attribute.quantityMeters = quantity;
            }
        }
    }

    // PADS generic custom FREETEXT stream resolver v1.
    //
    // Custom attribute definitions do not use the built-in "Strings" controller:
    // controlled saves show that their text records are serialized in a separate
    // stream and that the stream handles are not referenced elsewhere in the DB.
    // Consequently there is no trustworthy pointer join equivalent to the built-in
    // definition resolver.
    //
    // What is structural and repeatable is the ordering.  For each unresolved 0x6c
    // value class, PADS serializes:
    //
    //   <name component 0> ... <name component N-1> <value 0> ... <value M-1>
    //
    // where N is the graph-derived nameDepth and M is the number of VIA instances
    // carrying that same (valueClass, nameDepth).  Resolve all custom FREETEXT
    // groups in value-pool order and require the custom text stream to be consumed
    // exactly.  If any structural check fails, leave the attributes unresolved.
    // No literal attribute or value strings are matched here.

    if( valueRelocation )
    {
        struct TEXT_ATTRIBUTE_SLOT
        {
            size_t             valueOffset = 0;
            VIA_ATTRIBUTE_REF* attribute = nullptr;
        };

        struct TEXT_ATTRIBUTE_GROUP
        {
            uint32_t                         valueClass = 0;
            size_t                           nameDepth = 0;
            std::vector<TEXT_ATTRIBUTE_SLOT> slots;
        };

        using TEXT_GROUP_KEY = std::pair<uint32_t, size_t>;
        std::map<TEXT_GROUP_KEY, TEXT_ATTRIBUTE_GROUP> groupsByKey;

        for( VIA_LOCATION& via : viaLocations )
        {
            for( VIA_ATTRIBUTE_REF& attribute : via.attributes )
            {
                // Built-in attributes are already resolved by the generic name
                // resolver.  Only unresolved fallback nodes belong to this path.
                if( !attribute.name.empty()
                    || attribute.nameDepth == 0
                    || attribute.valuePointer < *valueRelocation )
                {
                    continue;
                }

                const size_t valueOffset =
                        static_cast<size_t>( attribute.valuePointer - *valueRelocation );

                if( valueOffset + PADS_ATTR_VALUE_BYTES > m_data.size()
                    || m_cursor.U32At( valueOffset + 0x04 ) != PADS_ATTR_VALUE_ACTIVE
                    || m_cursor.U32At( valueOffset + 0x08 ) != 0
                    || m_cursor.U32At( valueOffset + 0x0c ) != PADS_ATTR_VALUE_FREETEXT )
                {
                    continue;
                }

                const TEXT_GROUP_KEY key{ attribute.valueClass, attribute.nameDepth };
                TEXT_ATTRIBUTE_GROUP& group = groupsByKey[key];
                group.valueClass = attribute.valueClass;
                group.nameDepth = attribute.nameDepth;
                group.slots.push_back( { valueOffset, &attribute } );
            }
        }

        if( !groupsByKey.empty() )
        {
            struct CUSTOM_TEXT_RECORD
            {
                size_t      offset = 0;
                std::string text;
            };

            std::vector<CUSTOM_TEXT_RECORD> customTextRecords;

            // Custom text record observed in controlled saves:
            //   +0x00 u16 serialized length
            //   +0x02 u16 0xffff
            //   +0x04 u32 stream-local handle (0x10xxxxxx domain)
            // followed, within the short record header, by duplicate
            // { allocated, used } u16 lengths and printable payload.
            for( size_t offset = 0; offset + 32 <= m_data.size(); ++offset )
            {
                const uint16_t serializedLength = m_cursor.U16At( offset + 0x00 );

                if( serializedLength == 0 || serializedLength > 4096
                    || m_cursor.U16At( offset + 0x02 ) != 0xffff )
                {
                    continue;
                }

                const uint32_t stringHandle = m_cursor.U32At( offset + 0x04 );

                if( ( stringHandle & 0xff000000U ) != 0x10000000U )
                    continue;

                std::optional<size_t> payloadOffset;

                for( size_t probe = offset + 8;
                     probe + 4 + serializedLength <= m_data.size()
                     && probe < offset + 24;
                     ++probe )
                {
                    if( m_cursor.U16At( probe ) == serializedLength
                        && m_cursor.U16At( probe + 2 ) == serializedLength )
                    {
                        payloadOffset = probe + 4;
                        break;
                    }
                }

                if( !payloadOffset )
                    continue;

                std::string text;
                text.reserve( serializedLength );
                bool printable = true;

                for( uint16_t i = 0; i < serializedLength; ++i )
                {
                    const uint8_t ch = m_cursor.U8At( *payloadOffset + i );

                    if( ch == 0 )
                        break;

                    if( ch < 0x20 || ch > 0x7e )
                    {
                        printable = false;
                        break;
                    }

                    text.push_back( static_cast<char>( ch ) );
                }

                if( printable && !text.empty() )
                    customTextRecords.push_back( { offset, std::move( text ) } );
            }

            std::sort( customTextRecords.begin(), customTextRecords.end(),
                       []( const CUSTOM_TEXT_RECORD& aLeft,
                           const CUSTOM_TEXT_RECORD& aRight )
                       {
                           return aLeft.offset < aRight.offset;
                       } );

            std::vector<TEXT_ATTRIBUTE_GROUP*> orderedGroups;
            orderedGroups.reserve( groupsByKey.size() );

            for( auto& [key, group] : groupsByKey )
            {
                (void) key;

                std::sort( group.slots.begin(), group.slots.end(),
                           []( const TEXT_ATTRIBUTE_SLOT& aLeft,
                               const TEXT_ATTRIBUTE_SLOT& aRight )
                           {
                               return aLeft.valueOffset < aRight.valueOffset;
                           } );

                orderedGroups.push_back( &group );
            }

            std::sort( orderedGroups.begin(), orderedGroups.end(),
                       []( const TEXT_ATTRIBUTE_GROUP* aLeft,
                           const TEXT_ATTRIBUTE_GROUP* aRight )
                       {
                           return aLeft->slots.front().valueOffset
                                  < aRight->slots.front().valueOffset;
                       } );

            size_t requiredRecords = 0;

            for( const TEXT_ATTRIBUTE_GROUP* group : orderedGroups )
                requiredRecords += group->nameDepth + group->slots.size();

            // Because the custom stream currently has no pointer join back into
            // the graph, exact consumption is the discriminator against unrelated
            // printable data elsewhere in the binary.
            if( requiredRecords == customTextRecords.size() )
            {
                size_t cursor = 0;
                bool valid = true;

                for( TEXT_ATTRIBUTE_GROUP* group : orderedGroups )
                {
                    if( group->nameDepth == 0
                        || cursor + group->nameDepth + group->slots.size()
                                   > customTextRecords.size() )
                    {
                        valid = false;
                        break;
                    }

                    std::string attributeName;

                    for( size_t component = 0; component < group->nameDepth; ++component )
                    {
                        if( component != 0 )
                            attributeName += '.';

                        attributeName += customTextRecords[cursor + component].text;
                    }

                    cursor += group->nameDepth;

                    for( TEXT_ATTRIBUTE_SLOT& slot : group->slots )
                    {
                        slot.attribute->name = attributeName;
                        slot.attribute->textValue = customTextRecords[cursor].text;
                        ++cursor;
                    }
                }

                if( !valid || cursor != customTextRecords.size() )
                {
                    // Do not publish a partially reconstructed custom stream.
                    for( TEXT_ATTRIBUTE_GROUP* group : orderedGroups )
                    {
                        for( TEXT_ATTRIBUTE_SLOT& slot : group->slots )
                        {
                            slot.attribute->name.clear();
                            slot.attribute->textValue.reset();
                        }
                    }
                }
            }
        }
    }

    // PADS LIST structural collection decode v7 (consolidated).
    //
    // This replaces the old arithmetic +0x60 assumption with the actual SDB
    // collection model independently recovered by pads-walk v0.6 and verified
    // directly on ohdspIO_a21_pisello_no(4).pcb.
    //
    // AttributeTypeList A (stride 0x24):
    //   +0x14 : custom valueClass
    //   +0x18 : first AttributeTextItem handle
    //   +0x1c : item count
    //
    // AttributeTextItem A (stride 0x30):
    //   +0x14 : legacy Strings handle
    //   +0x18 : next item handle
    //   +0x1c : previous item handle
    //   +0x20 : owning AttributeTypeList A handle
    //
    // The TextItem list is circular. AttributeValue A +0x3c is the selected
    // TextItem handle; TextItem +0x24 identifies the owning AttributeTypeList.
    // The selected zero-based index and label are therefore recoverable
    // without assuming physical contiguity or searching by valueClass.
    //
    // Controlled current-board collection:
    //   "4" -> "5 e sapazio" -> "Due" -> "Uno" -> "tre" -> "4"
    // and selected handle 0x0D12EB00 resolves to index 2 / "Due".
    //
    // This also closes the old option-0 special case: "4" is an ordinary
    // TextItem once the real circular collection is followed.
    if( valueRelocation )
    {
        constexpr size_t PADS_LIST_A_BYTES = 0x24;
        constexpr size_t PADS_TEXTITEM_A_BYTES = 0x30;
        constexpr size_t PADS_VALUE_A_BYTES = 0x44;
        constexpr uint32_t PADS_TEXTITEM_TAG = 0x6b;

        struct PADS_A_PAGE
        {
            uint32_t virtualBase = 0;
            size_t   physicalStart = 0;
            size_t   bytes = 0;
        };

        auto findControllerTitle =
                [&]( const std::string& aName ) -> std::optional<size_t>
        {
            if( aName.empty() || aName.size() > 255 )
                return {};

            for( size_t offset = 1;
                 offset + aName.size() <= m_data.size();
                 ++offset )
            {
                if( m_cursor.U8At( offset - 1 ) != aName.size() )
                    continue;

                bool match = true;

                for( size_t i = 0; i < aName.size(); ++i )
                {
                    if( m_cursor.U8At( offset + i )
                        != static_cast<uint8_t>( aName[i] ) )
                    {
                        match = false;
                        break;
                    }
                }

                if( match )
                    return offset - 1;
            }

            return {};
        };

        auto parseAPages =
                [&]( const std::string& aName,
                     uint32_t aExpectedTag,
                     size_t aStride ) -> std::vector<PADS_A_PAGE>
        {
            std::vector<PADS_A_PAGE> pages;

            const std::optional<size_t> title = findControllerTitle( aName );

            if( !title )
            {
                return pages;
            }

            const size_t header = *title + 1 + aName.size();

            if( header + 48 > m_data.size() )
            {
                return {};
            }

            const uint32_t pageCount = m_cursor.U32At( header + 0x00 );
            const uint32_t tag = m_cursor.U32At( header + 0x20 );
            const uint32_t firstBytes = m_cursor.U32At( header + 0x24 );
            const uint32_t firstBase = m_cursor.U32At( header + 0x28 );


            if( pageCount == 0 || pageCount > 1024 )
            {
                return {};
            }

            if( tag != aExpectedTag )
            {
                return {};
            }

            if( firstBytes == 0 )
            {
                return {};
            }

            if( aExpectedTag != 0x6d && firstBytes % aStride != 0 )
            {

      return {};

    }

            size_t
 physical = header + 44;

            if( physical + firstBytes > m_data.size() )
            {
                return {};
            }


            pages.push_back( { firstBase, physical, firstBytes } );
            physical += firstBytes;

            for( uint32_t page = 1; page < pageCount; ++page )
            {
                if( physical + 12 > m_data.size() )
                {
                    return {};
                }

                const uint32_t pageTag = m_cursor.U32At( physical + 0x00 );
                const uint32_t pageBytes = m_cursor.U32At( physical + 0x04 );
                const uint32_t pageBase = m_cursor.U32At( physical + 0x08 );


                if( pageTag != aExpectedTag )
                {
                    return {};
                }

                if( pageBytes == 0
                    || ( aExpectedTag != 0x6d && pageBytes % aStride != 0 ) )
                {
                    return {};
                }

                if( physical + 12 + pageBytes > m_data.size() )
                {
                    return {};

               }


         physical += 12;
                pages.push_back( { pageBase, physical, pageBytes } );
                physical += pageBytes;
            }

            return pages;
        };

        auto resolveAHandle =
                [&]( const std::vector<PADS_A_PAGE>& aPages,
                     uint32_t aHandle,
                     size_t aRecordBytes ) -> std::optional<size_t>
        {
            for( const PADS_A_PAGE& page : aPages )
            {
                if( aHandle < page.virtualBase + 0x10 )
                    continue;

                const uint64_t relative =
                        static_cast<uint64_t>( aHandle )
                        - page.virtualBase - 0x10;

                if( relative + aRecordBytes > page.bytes
                    || relative % aRecordBytes != 0 )
                {
                    continue;
                }

                const size_t physical =
                        page.physicalStart + static_cast<size_t>( relative );

                if( physical + aRecordBytes <= m_data.size() )
                    return physical;
            }

            return {};
        };

        auto resolveLegacyString =
                [&]( uint32_t aStringHandle ) -> std::string
        {
        // The legacy Strings controller is:
        //
        //   CString "Strings"
        //   u32 state
        //   u32 num_headers
        //   u32 0xffffffff
        //   u32 header_table_bytes
        //   u32 saved_header_page_base
        //   u32 retained_state
        //   DBD_StringHdr[num_headers]     // 8 bytes each
        //   DBD_StringData pages           // 12-byte saved page header + payload
        //
        // Both the header table and the data pages are relocated at runtime
        // after a reconstructed 16-byte page header.
        static constexpr char STRINGS_NAME[] = "Strings";
        constexpr size_t STRINGS_NAME_LEN = sizeof( STRINGS_NAME ) - 1;
        constexpr uint32_t RUNTIME_PAGE_BIAS = 0x10;
        constexpr uint32_t DATA_PAGE_ALLOCATION = 0x00010000;

        std::optional<size_t> descriptor;

        for( size_t pos = 0; pos + 1 + STRINGS_NAME_LEN + 24 <= m_data.size(); ++pos )
        {
            if( m_cursor.U8At( pos ) != STRINGS_NAME_LEN )
                continue;

            bool nameMatches = true;

            for( size_t n = 0; n < STRINGS_NAME_LEN; ++n )
            {
                if( m_cursor.U8At( pos + 1 + n )
                    != static_cast<uint8_t>( STRINGS_NAME[n] ) )
                {
                    nameMatches = false;
                    break;
                }
            }

            if( !nameMatches )
                continue;

            const size_t candidate = pos + 1 + STRINGS_NAME_LEN;
            const uint32_t state = m_cursor.U32At( candidate + 0x00 );
            const uint32_t count = m_cursor.U32At( candidate + 0x04 );
            const uint32_t sentinel = m_cursor.U32At( candidate + 0x08 );
            const uint32_t tableBytes = m_cursor.U32At( candidate + 0x0C );

            if( state == 1 && sentinel == 0xFFFFFFFFU
                && static_cast<uint64_t>( count ) * 8 == tableBytes )
            {
                descriptor = candidate;
                break;
            }
        }

        if( !descriptor )
            return {};

        const uint32_t count = m_cursor.U32At( *descriptor + 0x04 );
        const uint32_t tableBytes = m_cursor.U32At( *descriptor + 0x0C );
        const uint32_t tableBase = m_cursor.U32At( *descriptor + 0x10 );

        if( aStringHandle < tableBase + RUNTIME_PAGE_BIAS )
            return {};

        const uint32_t headerDelta =
                aStringHandle - tableBase - RUNTIME_PAGE_BIAS;

        if( headerDelta % 8 != 0 )
            return {};

        const uint32_t index = headerDelta / 8;

        if( index >= count )
            return {};

        const size_t table = *descriptor + 0x18;
        const size_t tableEnd = table + tableBytes;

        if( !m_cursor.InBounds( table, tableBytes )
            || !m_cursor.InBounds( table + static_cast<size_t>( index ) * 8, 8 ) )
        {
            return {};
        }

        const size_t header = table + static_cast<size_t>( index ) * 8;
        const uint32_t dataHandle = m_cursor.U32At( header + 0x00 );

        size_t page = tableEnd;

        while( m_cursor.InBounds( page, 12 ) )
        {
            const uint32_t allocation = m_cursor.U32At( page + 0x00 );
            const uint32_t liveBytes = m_cursor.U32At( page + 0x04 );
            const uint32_t savedBase = m_cursor.U32At( page + 0x08 );

            if( allocation != DATA_PAGE_ALLOCATION || liveBytes > 0xFFF0
                || ( savedBase & 0xFFFFU ) != 0 )
            {
                break;
            }

            const size_t payload = page + 12;

            if( !m_cursor.InBounds( payload, liveBytes ) )
                return {};

            if( dataHandle >= savedBase + RUNTIME_PAGE_BIAS )
            {
                const uint64_t delta =
                        static_cast<uint64_t>( dataHandle )
                        - savedBase - RUNTIME_PAGE_BIAS;

                if( delta + 4 <= liveBytes )
                {
                    const size_t data = payload + static_cast<size_t>( delta );
                    const uint16_t capacity = m_cursor.U16At( data + 0 );
                    const uint16_t used = m_cursor.U16At( data + 2 );

                    if( capacity > 0 && used != 0xFFFF && used > 0
                        && used <= capacity
                        && static_cast<uint64_t>( delta ) + 4 + capacity <= liveBytes )
                    {
                        if( m_cursor.U8At( data + 3 + used ) != 0 )
                            return {};

                        std::string value;
                        value.reserve( used - 1 );

                        for( uint16_t n = 0; n + 1 < used; ++n )
                            value.push_back( static_cast<char>( m_cursor.U8At( data + 4 + n ) ) );

                        return value;
                    }
                }
            }

            page = payload + liveBytes;
        }

        return {};
    };

        const std::vector<PADS_A_PAGE> listPages =
                parseAPages( "AttributeTypeList", 0x6a, PADS_LIST_A_BYTES );
        const std::vector<PADS_A_PAGE> textPages =
                parseAPages( "AttributeTextItem", PADS_TEXTITEM_TAG,
                             PADS_TEXTITEM_A_BYTES );
        const std::vector<PADS_A_PAGE> valuePages =
                parseAPages( "AttributeValue", 0x6d, PADS_VALUE_A_BYTES );


        if( !listPages.empty() && !textPages.empty()
            && !valuePages.empty() )
        {
            for( VIA_LOCATION& via : viaLocations )
            {
                for( VIA_ATTRIBUTE_REF& attribute : via.attributes )
                {
                    if( attribute.valueClass == 0
                        || attribute.valuePointer < *valueRelocation )
                    {
                        continue;
                    }

                    const size_t valueOffset =
                            static_cast<size_t>(
                                    attribute.valuePointer - *valueRelocation );

                    if( valueOffset + PADS_ATTR_VALUE_BYTES > m_data.size()
                        || m_cursor.U32At( valueOffset + 0x04 )
                                   != PADS_ATTR_VALUE_ACTIVE
                        || m_cursor.U32At( valueOffset + 0x08 ) != 0
                        || m_cursor.U32At( valueOffset + 0x0c )
                                   != PADS_ATTR_VALUE_LIST )
                    {
                        continue;
                    }

                    // attribute.valuePointer identifies the compact
                    // AttributeValue B record (24 bytes). AttributeValue A
                    // is a separate 0x44-byte controller record:
                    //
                    //   A +0x0c -> B handle
                    //   A +0x3c -> selected AttributeTextItem
                    //
                    // Resolve the exact A record by its inverse B reference.
                    std::optional<size_t> valueAOffset;
                    bool ambiguousValueA = false;

                    for( const PADS_A_PAGE& page : valuePages )
                    {
                        // AttributeValue pages are byte-addressed 0xFFF0-byte
                        // virtual pages.  0xFFF0 is not divisible by the
                        // 0x44-byte A-record size, so record phase is not
                        // page-local.  Search 32-bit aligned candidates and
                        // accept only candidates whose +0x3c resolves to a
                        // real AttributeTextItem.
                        for( size_t local = 0;
                             local + PADS_VALUE_A_BYTES <= page.bytes;
                             local += 4 )
                        {
                            const size_t off = page.physicalStart + local;

                            if( m_cursor.U32At( off + 0x0c )
                                != attribute.valuePointer )
                            {
                                continue;
                            }

                            const uint32_t candidateSelected =
                                    m_cursor.U32At( off + 0x3c );

                            if( candidateSelected == 0
                                || !resolveAHandle( textPages,
                                                    candidateSelected,
                                                    PADS_TEXTITEM_A_BYTES ) )
                            {
                                continue;
                            }


                            if( valueAOffset )
                            {
                                ambiguousValueA = true;
                                break;
                            }

                            valueAOffset = off;
                        }

                        if( ambiguousValueA )
                            break;
                    }

                    if( ambiguousValueA || !valueAOffset )
                    {
                        continue;
                    }

                    const uint32_t selected =
                            m_cursor.U32At( *valueAOffset + 0x3c );

                    if( selected == 0 )
                        continue;

                    const std::optional<size_t> selectedItem =
                            resolveAHandle( textPages, selected,
                                            PADS_TEXTITEM_A_BYTES );

                    // AttributeTextItem A +0x24 points back to the exact
                    // AttributeTypeList owner. This removes the old global
                    // search by valueClass and its possible ambiguity.
                    if( !selectedItem )
                        continue;

                    const uint32_t listHandle =
                            m_cursor.U32At( *selectedItem + 0x24 );

                    if( listHandle == 0 )
                    {
                        continue;
                    }

                    const std::optional<size_t> listOffset =
                            resolveAHandle( listPages, listHandle,
                                            PADS_LIST_A_BYTES );

                    if( !listOffset )
                    {
                        continue;
                    }

                    // Cross-check the structural owner against the value class
                    // already recovered from the attribute definition.
                    if( m_cursor.U32At( *listOffset + 0x18 )
                        != attribute.valueClass )
                    {
                        continue;
                    }

                    const uint32_t first =
                            m_cursor.U32At( *listOffset + 0x1c );
                    const uint32_t count =
                            m_cursor.U32At( *listOffset + 0x20 );

                    if( first == 0 || count == 0 || count > 4096 )
                    {
                        continue;
                    }

                    uint32_t current = first;
                    std::set<uint32_t> seen;
                    std::optional<int64_t> selectedIndex;
                    std::optional<std::string> selectedLabel;
                    bool validRing = true;

                    for( uint32_t index = 0; index < count; ++index )
                    {
                        if( current == 0 || !seen.insert( current ).second )
                        {
                            validRing = false;
                            break;
                        }

                        const std::optional<size_t> item =
                                resolveAHandle( textPages, current,
                                                PADS_TEXTITEM_A_BYTES );

                        if( !item )
                        {
                            validRing = false;
                            break;
                        }

                        const uint32_t stringHandle =
                                m_cursor.U32At( *item + 0x18 );
                        const uint32_t next =
                                m_cursor.U32At( *item + 0x1c );
                        const uint32_t previous =
                                m_cursor.U32At( *item + 0x20 );
                        const uint32_t owner =
                                m_cursor.U32At( *item + 0x24 );


                        if( owner != listHandle || next == 0 || previous == 0 )
                        {
                            validRing = false;
                            break;
                        }

                        const std::optional<size_t> nextItem =
                                resolveAHandle( textPages, next,
                                                PADS_TEXTITEM_A_BYTES );
                        const std::optional<size_t> previousItem =
                                resolveAHandle( textPages, previous,
                                                PADS_TEXTITEM_A_BYTES );

                        if( !nextItem || !previousItem )
                        {
                            validRing = false;
                            break;
                        }

                        // Validate both directions of the circular collection,
                        // not only the forward path up to the selected item.
                        if( m_cursor.U32At( *nextItem + 0x20 ) != current
                            || m_cursor.U32At( *previousItem + 0x1c ) != current )
                        {
                            validRing = false;
                            break;
                        }

                        if( current == selected )
                        {
                            selectedIndex = static_cast<int64_t>( index );

                            const std::string label =
                                    resolveLegacyString( stringHandle );

                            if( !label.empty() )
                                selectedLabel = label;
                        }


         current = next;
                    }

                    if( !validRing
                        || seen.size() != static_cast<size_t>( count )
                        || current != first
                        || !selectedIndex )
                    {
                        continue;
                    }


                    attribute.listIndex = *selectedIndex;

                    if( selectedLabel )
                        attribute.listValue = *selectedLabel;
                }
            }
        }
    }

    // Decode additive scalar PADS VIA values v3.
    //
    // IMPORTANT: this block is intentionally downstream-only. It consumes
    // valueRelocation after the validated QUANTITY and custom FREETEXT paths
    // have completed. It does not participate in relocation discovery,
    // attribute-name resolution, graph traversal, or CAM mask semantics.
    //
    // Controlled saves establish:
    //   0x65 BOOLEAN : uint32 payload at +0x10, 0 = false, 1 = true
    //   0x66 INTEGER : signed int32 payload at +0x10
    if( valueRelocation )
    {
        for( VIA_LOCATION& via : viaLocations )
        {
            for( VIA_ATTRIBUTE_REF& attribute : via.attributes )
            {
                if( attribute.name == "CAM.Solder mask.Adjust"
                    || attribute.valuePointer < *valueRelocation )
                {
                    continue;
                }

                const size_t valueOffset =
                        static_cast<size_t>( attribute.valuePointer - *valueRelocation );

                if( valueOffset + PADS_ATTR_VALUE_BYTES > m_data.size()
                    || m_cursor.U32At( valueOffset + 0x04 ) != PADS_ATTR_VALUE_ACTIVE
                    || m_cursor.U32At( valueOffset + 0x08 ) != 0 )
                {
                    continue;
                }


                const uint32_t valueType =
                        customValueType( attribute.valuePointer ).value_or( 0xffffffffU );

                if( valueType == PADS_ATTR_VALUE_BOOLEAN )
                {
                    const uint32_t raw = m_cursor.U32At( valueOffset + 0x10 );

                    if( raw <= 1 )
                        attribute.booleanValue = raw != 0;
                }
                else if( valueType == PADS_ATTR_VALUE_INTEGER )
                {
                    const uint32_t raw = m_cursor.U32At( valueOffset + 0x10 );

                    attribute.integerValue =
                            static_cast<int64_t>( static_cast<int32_t>( raw ) );
                }
                else if( valueType == PADS_ATTR_VALUE_QUANTITY )
                {
                    // PADS downstream QUANTITY decode v1.
                    //
                    // Custom value-pointer lag/root-first corrections have
                    // completed by this point. Decode the final 0x68 record
                    // exactly like the validated built-in QUANTITY path.
                    uint64_t bits = 0;

                    for( size_t byte = 0; byte < sizeof( bits ); ++byte )
                    {
                        bits |= static_cast<uint64_t>(
                                        m_cursor.U8At( valueOffset + 0x10 + byte ) )
                                << ( byte * 8 );
                    }

                    double quantity = 0.0;
                    std::memcpy( &quantity, &bits, sizeof( quantity ) );

                    if( std::isfinite( quantity ) )
                        attribute.quantityMeters = quantity;
                }
            }
        }
    }

    // Co-located vias are one physical via serialized once per junction that touches it, so the
    // survivor takes the strongest net evidence any of them carries.
    std::map<std::pair<int32_t, int32_t>, VIA_LOCATION> uniqueVias;

    for( VIA_LOCATION& via : viaLocations )
    {
        auto [it, inserted] = uniqueVias.try_emplace( std::make_pair( via.x, via.y ) );

        if( inserted )
        {
            it->second = std::move( via );
            continue;
        }

        VIA_LOCATION& existing = it->second;

        if( existing.viaIndex != via.viaIndex )
            THROW_IO_ERROR( "Conflicting co-located PADS via definitions" );

        if( existing.attributeHandle != 0 && via.attributeHandle != 0
            && existing.attributeHandle != via.attributeHandle )
        {
            THROW_IO_ERROR( "Conflicting co-located PADS via attribute handles" );
        }

        if( existing.attributeHandle == 0 )
            existing.attributeHandle = via.attributeHandle;


        if( existing.attributes.empty() )
            existing.attributes = std::move( via.attributes );
        else if( !via.attributes.empty() && existing.attributeHandle != via.attributeHandle )
            THROW_IO_ERROR( "Conflicting co-located PADS via attributes" );

        if( via.relationshipNet )
        {
            if( existing.relationshipNet && existing.netName != via.netName )
                THROW_IO_ERROR( "Conflicting co-located PADS via relationships" );

            existing.netName = std::move( via.netName );
            existing.relationshipNet = true;
        }
        else if( !existing.relationshipNet && !via.netName.empty() )
        {
            if( !existing.netName.empty() && existing.netName != via.netName )
                THROW_IO_ERROR( "Conflicting co-located PADS via net state" );

            existing.netName = std::move( via.netName );
        }
    }

    std::vector<VIA_LOCATION> deduplicated;
    deduplicated.reserve( uniqueVias.size() );

    for( auto& [coordinate, via] : uniqueVias )
        deduplicated.push_back( std::move( via ) );

    return deduplicated;
}


std::map<std::string, ROUTE> BINARY_PARSER::seedRoutesFromVias( const std::vector<VIA_LOCATION>& aVias ) const
{
    std::map<std::string, ROUTE> routes;

    for( const VIA_LOCATION& via : aVias )
    {
        ROUTE& route = routes[via.netName];
        route.net_name = via.netName;

        VIA viaDef;
        viaDef.location.x = static_cast<double>( via.x );
        viaDef.location.y = static_cast<double>( via.y );
        viaDef.start_layer = 1;
        viaDef.end_layer = m_parameters.layer_count;

        for( const VIA_ATTRIBUTE_REF& binaryAttribute : via.attributes )
        {
            if( binaryAttribute.name.empty() )
                continue;

            PADS_TYPED_ATTRIBUTE attribute;
            attribute.name = binaryAttribute.name;

            if( binaryAttribute.quantityMeters )
            {
                attribute.type = PADS_ATTRIBUTE_TYPE::QUANTITY;
                attribute.value = *binaryAttribute.quantityMeters;
            }
            else if( binaryAttribute.textValue )
            {
                attribute.type = PADS_ATTRIBUTE_TYPE::TEXT;
                attribute.value = *binaryAttribute.textValue;
            }
            else if( binaryAttribute.booleanValue )
            {
                attribute.type = PADS_ATTRIBUTE_TYPE::BOOLEAN;
                attribute.value = *binaryAttribute.booleanValue;
            }
            else if( binaryAttribute.integerValue )
            {
                attribute.type = PADS_ATTRIBUTE_TYPE::INTEGER;
                attribute.value = *binaryAttribute.integerValue;
            }
            else if( binaryAttribute.listValue )
            {
                attribute.type = PADS_ATTRIBUTE_TYPE::LIST;
                attribute.value = *binaryAttribute.listValue;
            }
            else if( binaryAttribute.listIndex )
            {
                attribute.type = PADS_ATTRIBUTE_TYPE::LIST;
                attribute.value = *binaryAttribute.listIndex;
            }
            else
            {
                continue;
            }

            viaDef.attributes.push_back( std::move( attribute ) );
        }

        if( via.viaIndex >= 0 && static_cast<size_t>( via.viaIndex ) < m_decalNameTable.size() )
        {
            viaDef.name = m_decalNameTable[via.viaIndex];

            auto decalIt = m_decals.find( viaDef.name );

            if( decalIt != m_decals.end() )
            {
                auto stackIt = decalIt->second.pad_stacks.find( 1 );

                if( stackIt == decalIt->second.pad_stacks.end() )
                    stackIt = decalIt->second.pad_stacks.find( 0 );

                if( stackIt != decalIt->second.pad_stacks.end() && !stackIt->second.empty() )
                {
                    viaDef.stack = stackIt->second;

                    auto spanIt = decalIt->second.drill_spans.find( stackIt->first );

                    if( spanIt != decalIt->second.drill_spans.end() && spanIt->second.first > 0
                        && spanIt->second.second > 0 )
                    {
                        // The pair is stored in either order and is not bounded by the layer
                        // count, so normalize and range-check it here the way the ASCII path
                        // does rather than let a stale byte surface as an unusable via span
                        int spanStart = std::min( spanIt->second.first, spanIt->second.second );
                        int spanEnd = std::max( spanIt->second.first, spanIt->second.second );

                        if( spanEnd <= m_parameters.layer_count )
                        {
                            viaDef.start_layer = spanStart;
                            viaDef.end_layer = spanEnd;
                        }
                    }
                }
            }
        }

        if( viaDef.stack.empty() )
        {
            const std::string name = via.viaIndex >= 0 && static_cast<size_t>( via.viaIndex ) < m_decalNameTable.size()
                                             ? m_decalNameTable[via.viaIndex]
                                             : std::string( "<out-of-range>" );
            THROW_IO_ERROR(
                    wxString::Format( "Invalid PADS via padstack reference %d (%s)", via.viaIndex, name.c_str() ) );
        }

        route.vias.push_back( std::move( viaDef ) );
    }

    return routes;
}


void BINARY_PARSER::decodeRoutedCopper( std::map<std::string, ROUTE>& aRoutes )
{
    const SDB_SECTION* routeObjects = getSection( SECTION::RouteObjects );
    const SDB_SECTION* routeLayers = getSection( SECTION::RouteLayers );
    const SDB_SECTION* routeCells = getSection( SECTION::RouteCells );

    if( !routeObjects || !routeLayers || !routeCells )
        THROW_IO_ERROR( "Missing PADS route controllers" );

    if( routeLayers->count == 0 || static_cast<uint64_t>( routeLayers->count ) * 2 != routeLayers->totalBytes )
    {
        THROW_IO_ERROR( "Invalid PADS route-layer controller extent" );
    }

    if( static_cast<uint64_t>( routeCells->count ) * 12 != routeCells->totalBytes )
        THROW_IO_ERROR( "Invalid PADS route-cell controller extent" );

    if( routeObjects->count == 0 )
    {
        if( routeObjects->totalBytes != 0 || routeCells->count != 0 )
            THROW_IO_ERROR( "Invalid empty PADS route-object controller" );

        return;
    }

    if( ( routeObjects->stride != 36 && routeObjects->stride != 48 )
        || static_cast<uint64_t>( routeObjects->count ) * routeObjects->stride != routeObjects->totalBytes )
    {
        THROW_IO_ERROR( "Invalid PADS route-object controller extent" );
    }

    struct ROUTE_OBJECT
    {
        int32_t  width = 0;
        uint32_t style = 0;
        uint32_t cellCount = 0;
        uint32_t startTeardrop = 0;
        uint32_t endTeardrop = 0;
    };

    size_t           objectBytes = routeObjects->physicalBytes;
    size_t           layerTable = routeLayers->physicalOffset;
    std::vector<int> serializedLayerOrder;
    bool             legacyObjects = routeObjects->stride == 36;
    size_t           objectStride = legacyObjects ? 36 : 48;
    size_t           widthOffset = legacyObjects ? 8 : 20;
    size_t           cellCountOffset = legacyObjects ? 24 : 36;

    auto ringU32 = [&]( size_t aRingStart, size_t aOffset )
    {
        uint32_t value = 0;

        for( size_t byte = 0; byte < 4; ++byte )
        {
            size_t physical = aRingStart + ( aOffset + byte ) % objectBytes;
            value |= static_cast<uint32_t>( m_cursor.U8At( physical ) ) << ( byte * 8 );
        }

        return value;
    };

    std::vector<bool> seenLayers( routeLayers->physicalCount, false );
    serializedLayerOrder.reserve( routeLayers->physicalCount );

    for( uint32_t layer = 0; layer < routeLayers->physicalCount; ++layer )
    {
        uint16_t serializedLayer = m_cursor.U16At( layerTable + static_cast<size_t>( layer ) * 2 );

        if( serializedLayer >= routeLayers->physicalCount || seenLayers[serializedLayer] )
            THROW_IO_ERROR( "Invalid PADS route-layer permutation" );

        seenLayers[serializedLayer] = true;
        serializedLayerOrder.push_back( serializedLayer );
    }

    if( layerTable == 0 )
        return;

    size_t                    ringStart = routeObjects->physicalOffset;
    std::vector<ROUTE_OBJECT> objects;

    for( uint32_t i = 0; i < routeObjects->physicalCount; ++i )
    {
        size_t       base = ( 32 + static_cast<size_t>( i ) * objectStride ) % objectBytes;
        ROUTE_OBJECT object;

        object.width = static_cast<int32_t>( ringU32( ringStart, base + widthOffset ) ) * 4;
        object.style = ringU32( ringStart, base + ( legacyObjects ? 20 : 32 ) );
        object.cellCount = ringU32( ringStart, base + cellCountOffset );
        // Binary teardrop endpoints v1.23.  In both known layouts the endpoint
        // parameter pair occupies the descriptor tail followed by the next logical
        // descriptor head, so the second word straddles the route-object ring.
        //
        // PowerPCB 4 / v0x2017 uses 36-byte descriptors.  Comparison of
        // 30382_F02.pcb with its ASCII export identifies +32/+36 as the PADS
        // teardrop words: the low fields decode to the exported 90/90 values and
        // match the teardrop-bearing route endpoints.  Keep this restricted to
        // v0x2017 until the other legacy dialects are validated independently.
        if( legacyObjects && m_version == 0x2017 )
        {
            object.startTeardrop = ringU32( ringStart, base + 32 );
            object.endTeardrop = ringU32( ringStart, base + 36 );
        }
        else if( !legacyObjects && m_version == 0x2026 )
        {
            object.startTeardrop = ringU32( ringStart, base + 44 );
            object.endTeardrop = ringU32( ringStart, base + 48 );
        }

        objects.push_back( object );
    }

    struct ROUTE_CELL
    {
        int32_t x1 = 0;
        int32_t y = 0;
        int32_t x2 = 0;
    };

    size_t                  cellStart = routeCells->physicalOffset;
    std::vector<ROUTE_CELL> cells;

    for( uint32_t i = 0; i < routeCells->count; ++i )
    {
        size_t  base = cellStart + static_cast<size_t>( i ) * 12;
        int32_t first = m_cursor.I32At( base );
        int32_t second = m_cursor.I32At( base + 4 );
        int32_t third = m_cursor.I32At( base + 8 );

        cells.push_back( { first, second, third } );
    }

    size_t cursor = 0;

    struct DECODED_TRACK
    {
        TRACK       track;
        std::string netName;
        uint32_t startTeardrop = 0;
        uint32_t endTeardrop = 0;
    };

    std::vector<DECODED_TRACK> decodedPieces;

    // Each object's layer, its route-node handle and the nets that handle reaches come from the
    // section-25/26/27/29/61 allocator graph, which is decoded whole before any cell is read.
    const ROUTE_OBJECT_NODES nodes = resolveRouteObjectNodes( *routeLayers, objects.size(), serializedLayerOrder );

    const std::vector<int>&                     objectLayers = nodes.layers;
    const std::vector<uint32_t>&                objectHandles = nodes.handles;
    const std::map<uint32_t, std::set<size_t>>& routeNodeNets = nodes.handleNets;

    struct ROUTE_CHUNK
    {
        size_t objectIndex = 0;
        size_t cellStart = 0;
    };

    std::vector<ROUTE_CHUNK> chunks;

    // The object array is a ring whose logical base is 32 bytes into its physical
    // storage. Its last descriptor therefore owns the first cell chunk, followed by
    // descriptors 0..N-2. The descriptor cell counts partition the cell stream exactly.
    for( size_t sequence = 0; sequence < objects.size(); ++sequence )
    {
        size_t match = ( sequence + objects.size() - 1 ) % objects.size();

        if( cursor + objects[match].cellCount > cells.size() )
            THROW_IO_ERROR( "Invalid PADS route-cell partition" );

        const ROUTE_OBJECT& object = objects[match];

        // 0x100 and 0x1000 are the serialized jumper and via/special bits used by
        // the PADS ROUTE writer. Their cells belong to those auxiliary objects, not
        // ordinary routed-copper polylines.
        if( object.width > 0 && ( object.style & 0x1100 ) == 0 )
            chunks.push_back( { match, cursor } );

        cursor += object.cellCount;
    }

    if( cursor != cells.size() )
        THROW_IO_ERROR( "Invalid PADS route-cell extent" );

    for( const ROUTE_CHUNK& chunk : chunks )
    {
        const ROUTE_OBJECT& object = objects[chunk.objectIndex];

        TRACK track;
        track.layer = objectLayers[chunk.objectIndex];
        track.width = object.width;

        if( track.layer <= 0 || static_cast<size_t>( track.layer ) >= m_layerInfos.size() )
            THROW_IO_ERROR( "Invalid PADS route-object layer" );

        int routingDirection = m_layerInfos[track.layer].routing_direction;

        if( routingDirection < 0 || routingDirection > 4 )
            THROW_IO_ERROR( "Invalid PADS routing direction" );

        bool fixedIsX = routingDirection == 1;

        for( size_t j = 0; j < object.cellCount; ++j )
        {
            const ROUTE_CELL& cell = cells[chunk.cellStart + j];
            double            x1 = fixedIsX ? cell.x1 : cell.y;
            double            y1 = fixedIsX ? cell.y : cell.x1;
            double            x2 = fixedIsX ? cell.x2 : cell.y;
            double            y2 = fixedIsX ? cell.y : cell.x2;

            if( track.points.empty() || track.points.back().x != x1 || track.points.back().y != y1 )
            {
                track.points.emplace_back( x1, y1 );
            }

            if( x1 != x2 || y1 != y2 )
                track.points.emplace_back( x2, y2 );
        }

        if( track.points.size() < 2 )
            continue;
        auto                  handleIt = routeNodeNets.find( objectHandles[chunk.objectIndex] );
        std::optional<size_t> netIndex;

        if( handleIt == routeNodeNets.end() )
            THROW_IO_ERROR( "Missing PADS route-object node relationship" );

        const std::set<size_t>& handleNets = handleIt->second;

        if( handleNets.size() > 1 )
            THROW_IO_ERROR( wxString::Format( "Conflicting PADS route-object handle nets "
                                              "(object %zu, handle 0x%08X, nets %zu)",
                                              chunk.objectIndex, objectHandles[chunk.objectIndex],
                                              handleNets.size() ) );

        if( handleNets.size() == 1 )
            netIndex = *handleNets.begin();

        if( !netIndex || *netIndex >= m_nets.size() )
        {
            const ARC_POINT& first = track.points.front();
            const ARC_POINT& last = track.points.back();
            THROW_IO_ERROR( fmt::format( "Missing PADS route-object net relationship "
                                         "(object {}, handle 0x{:08X}, layer {}, cells {}, "
                                         "first {:.0f},{:.0f}, last {:.0f},{:.0f})",
                                         chunk.objectIndex, objectHandles[chunk.objectIndex], track.layer,
                                         object.cellCount, first.x, first.y, last.x, last.y ) );
        }

        decodedPieces.push_back( { std::move( track ), m_nets[*netIndex].name,
                                  object.startTeardrop, object.endTeardrop } );
    }

    for( DECODED_TRACK& decoded : decodedPieces )
    {
        ROUTE& route = aRoutes[decoded.netName];
        route.net_name = decoded.netName;

        // The route descriptor owns one parameter word per physical endpoint.
        //
        // PowerPCB 4 / binary v0x2017 does NOT encode a unique ASCII P/N side here:
        // one section-62 route object can be shared by multiple section-24 pin-pair
        // traversals and can therefore be P in one traversal and N in another.
        // For that dialect preserve START/END only. The +32/+36 words remain attached
        // to the same physical endpoints and therefore keep the imported copper exact.
        //
        // 0x80000 is a modern endpoint-suppression bit; do not apply that interpretation
        // to the legacy v0x2017 state word.
        auto addTeardrop = [&]( bool aStart, uint32_t aWord )
        {
            if( aWord == 0 || ( !legacyObjects && ( aWord & 0x00080000 ) != 0 ) )
                return;

            const TRACK& track = decoded.track;

            if( track.points.size() < 2 )
                return;

            const auto& point = aStart ? track.points.front() : track.points.back();
            const auto& neighbour = aStart ? track.points[1]
                                           : track.points[track.points.size() - 2];

            TEARDROP td;
            td.x = point.x;
            td.y = point.y;
            td.layer = track.layer;

            double length = aWord & 0x3FF;
            double width = ( aWord >> 10 ) & 0x7F;
            char shape = ( aWord & 0x40000 ) ? 'C' : ( aWord & 0x20000 ) ? 'L' : 'D';
            bool adjustable = ( aWord & 0x100000 ) != 0;

            if( length <= 0 || width <= 0 )
                return;

            if( aStart )
            {
                // "next" is local polyline adjacency here, not an assertion that
                // this physical endpoint is ASCII side N.
                td.has_next = true;
                td.next_connected = true;
                td.next_point = { neighbour.x, neighbour.y };
                td.next_layer = track.layer;
                td.next_width = width;
                td.next_length = length;
                td.next_shape = shape;
                td.next_adjustable = adjustable;
            }
            else
            {
                // Likewise "previous" is local adjacency at the physical END.
                td.has_previous = true;
                td.previous_connected = true;
                td.previous_point = { neighbour.x, neighbour.y };
                td.previous_layer = track.layer;
                td.previous_width = width;
                td.previous_length = length;
                td.previous_shape = shape;
                td.previous_adjustable = adjustable;
            }

            if( legacyObjects && m_version == 0x2017 )
            {
                td.logical_side_known = false;
                td.physical_endpoint = aStart ? 'S' : 'E';
                td.original_spec = fmt::format(
                        "PADS binary 0x{:04X} endpoint {} {} {} {}{}; raw=0x{:08X}",
                        m_version, aStart ? "START" : "END", width, length,
                        shape == 'D' ? "" : shape == 'C' ? "C" : "L",
                        adjustable ? "A" : "", aWord );
            }
            else
            {
                td.original_spec = fmt::format(
                        "PADS binary 0x{:04X} TEARDROP {} {} {} {}{}; raw=0x{:08X}",
                        m_version, aStart ? "N" : "P", width, length,
                        shape == 'D' ? "" : shape == 'C' ? "C" : "L",
                        adjustable ? "A" : "", aWord );
            }

            route.teardrops.push_back( std::move( td ) );
        };

        addTeardrop( true, decoded.startTeardrop );
        addTeardrop( false, decoded.endTeardrop );
        route.tracks.push_back( std::move( decoded.track ) );
    }
}


BINARY_PARSER::ROUTE_OBJECT_NODES
BINARY_PARSER::resolveRouteObjectNodes( const SDB_SECTION& aRouteLayers, size_t aObjectCount,
                                        const std::vector<int>& aSerializedLayerOrder )
{
    ROUTE_OBJECT_NODES nodes;
    nodes.layers.assign( aObjectCount, 0 );
    nodes.handles.assign( aObjectCount, 0 );

    auto padsLayerForSerializedIndex = [&]( size_t aIndex )
    {
        return aIndex < aSerializedLayerOrder.size() ? aSerializedLayerOrder[aIndex] + 1
                                                     : static_cast<int>( aIndex ) + 1;
    };

    const SDB_SECTION* routeController = getSection( 25 );
    const SDB_SECTION* allocatorDescriptors = getSection( 26 );
    const SDB_SECTION* layerObjectCounts = getSection( 27 );
    const SDB_SECTION* layerObjectHandles = getSection( 29 );
    const SDB_SECTION* routeNodes = getSection( 61 );

    if( !routeController || !allocatorDescriptors || !layerObjectCounts || !layerObjectHandles || !routeNodes
        || !m_cursor.InBounds( routeController->physicalOffset + 180, 8 )
        || layerObjectCounts->physicalCount != aRouteLayers.physicalCount )
    {
        THROW_IO_ERROR( "Invalid PADS route allocator controllers" );
    }

    std::array<uint16_t, 4> allocatorPageCounts;

    for( size_t group = 0; group < allocatorPageCounts.size(); ++group )
        allocatorPageCounts[group] = m_cursor.U16At( routeController->physicalOffset + 180 + group * 2 );

    size_t nodePageStart =
            static_cast<size_t>( allocatorPageCounts[0] ) + allocatorPageCounts[1] + allocatorPageCounts[2];
    size_t nodePageCount = allocatorPageCounts[3];

    if( nodePageCount == 0 || nodePageStart + nodePageCount > allocatorDescriptors->physicalCount )
        THROW_IO_ERROR( "Invalid PADS route node page group" );

    struct NODE_PAGE
    {
        uint32_t base = 0;
        uint32_t liveCount = 0;
        size_t   firstOrdinal = 0;
    };

    std::vector<NODE_PAGE> nodePages;
    size_t                 allocatedNodes = 0;

    for( size_t page = 0; page < nodePageCount; ++page )
    {
        size_t   descriptor = allocatorDescriptors->physicalOffset + ( nodePageStart + page ) * 12;
        uint32_t liveCount;

        if( page + 1 < nodePageCount )
            liveCount = m_cursor.U32At( descriptor + 20 );
        else if( allocatedNodes <= routeNodes->physicalCount )
            liveCount = routeNodes->physicalCount - allocatedNodes;
        else
            THROW_IO_ERROR( "Invalid PADS route node page counts" );

        nodePages.push_back( { m_cursor.U32At( descriptor ), liveCount, allocatedNodes } );
        allocatedNodes += liveCount;
    }

    if( allocatedNodes != routeNodes->physicalCount )
        THROW_IO_ERROR( "Invalid PADS route node extent" );

    std::vector<uint32_t> routeNodeHandles;
    routeNodeHandles.reserve( routeNodes->physicalCount );

    for( const NODE_PAGE& page : nodePages )
    {
        for( uint32_t index = 0; index < page.liveCount; ++index )
            routeNodeHandles.push_back( page.base + index * 56 );
    }

    std::map<uint32_t, size_t> routeNodeOrdinals;

    for( size_t ordinal = 0; ordinal < routeNodeHandles.size(); ++ordinal )
        routeNodeOrdinals.emplace( routeNodeHandles[ordinal], ordinal );

    std::vector<std::vector<size_t>> routeNodeLinks( routeNodeHandles.size() );

    for( size_t ordinal = 0; ordinal < routeNodeHandles.size(); ++ordinal )
    {
        size_t nodeOffset = routeNodes->physicalOffset + ordinal * 12;

        for( uint32_t linkedHandle : { m_cursor.U32At( nodeOffset ), m_cursor.U32At( nodeOffset + 4 ) } )
        {
            auto linkedIt = routeNodeOrdinals.find( linkedHandle );

            if( linkedIt == routeNodeOrdinals.end() )
                continue;
            routeNodeLinks[linkedIt->second].push_back( ordinal );
        }
    }

    // A node's nets are those of the nearest junctions reachable from it, taking every junction
    // at that first distance and stopping there rather than draining the whole component -- a
    // deeper junction belongs to a different net and must not bleed into this one. The visited
    // marks are stamped with the root ordinal so the buffers survive across roots unallocated.
    std::map<uint32_t, std::set<size_t>>& routeNodeNets = nodes.handleNets;
    std::vector<uint32_t>                 visitedStamp( routeNodeHandles.size(), UINT32_MAX );
    std::vector<size_t>                   frontier;
    std::vector<size_t>                   next;

    for( size_t root = 0; root < routeNodeHandles.size(); ++root )
    {
        std::set<size_t> componentNets;

        visitedStamp[root] = static_cast<uint32_t>( root );
        frontier.assign( 1, root );

        while( !frontier.empty() && componentNets.empty() )
        {
            next.clear();

            for( size_t ordinal : frontier )
            {
                auto netIt = m_junctionHandleNets.find( routeNodeHandles[ordinal] );

                if( netIt != m_junctionHandleNets.end() )
                    componentNets.insert( netIt->second.begin(), netIt->second.end() );

                for( size_t linked : routeNodeLinks[ordinal] )
                {
                    if( visitedStamp[linked] == static_cast<uint32_t>( root ) )
                        continue;
                    visitedStamp[linked] = static_cast<uint32_t>( root );
                    next.push_back( linked );
                }
            }

            frontier.swap( next );
        }

        routeNodeNets.emplace( routeNodeHandles[root], std::move( componentNets ) );
    }

    auto nodeOrdinal = [&]( uint32_t aHandle ) -> std::optional<size_t>
    {
        auto it = routeNodeOrdinals.find( aHandle );

        if( it != routeNodeOrdinals.end() )
            return it->second;

        return std::nullopt;
    };

    std::vector<int>        serializedObjectLayers;
    std::vector<uint32_t>   serializedObjectHandles;
    std::map<uint32_t, int> routeHandleLayers;
    size_t                  handleOrdinal = 0;

    for( size_t layer = 0; layer < layerObjectCounts->physicalCount; ++layer )
    {
        uint32_t count = m_cursor.U32At( layerObjectCounts->physicalOffset + layer * 4 );

        if( handleOrdinal + count > layerObjectHandles->physicalCount )
            THROW_IO_ERROR( "Invalid PADS per-layer route handle counts" );

        for( size_t index = 0; index < count; ++index, ++handleOrdinal )
        {
            uint32_t handle = m_cursor.U32At( layerObjectHandles->physicalOffset + handleOrdinal * 4 );

            if( handle == 0 )
                continue;
            int padsLayer = padsLayerForSerializedIndex( layer );
            auto [layerIt, inserted] = routeHandleLayers.emplace( handle, padsLayer );

            if( !inserted && layerIt->second != padsLayer )
                THROW_IO_ERROR( "Conflicting PADS route-handle layers" );

            auto ordinal = nodeOrdinal( handle );

            if( !ordinal )
                THROW_IO_ERROR( "Invalid PADS route node handle" );

            uint32_t classTag = m_cursor.U32At( routeNodes->physicalOffset + *ordinal * 12 + 8 );

            if( ( classTag & 0x00800000 ) != 0 )
            {
                serializedObjectLayers.push_back( padsLayer );
                serializedObjectHandles.push_back( handle );
            }
        }
    }

    if( handleOrdinal != layerObjectHandles->physicalCount || serializedObjectLayers.size() != aObjectCount )
    {
        THROW_IO_ERROR( "Invalid PADS route object-node mapping" );
    }

    for( size_t sequence = 0; sequence < serializedObjectLayers.size(); ++sequence )
    {
        size_t object = ( sequence + aObjectCount - 1 ) % aObjectCount;
        nodes.layers[object] = serializedObjectLayers[sequence];
        nodes.handles[object] = serializedObjectHandles[sequence];
    }

    return nodes;
}


void BINARY_PARSER::parseCopperShapes()
{
    const SDB_SECTION* sec10 = getSection( SECTION::DrwItems );
    const SDB_SECTION* sec11 = getSection( SECTION::GraphicPieces );
    const SDB_SECTION* sec12 = getSection( SECTION::Vertices );

    if( m_version <= 0x2022 )
        return;

    if( !sec10 || !sec11 || !sec12 )
        THROW_IO_ERROR( "Missing PADS copper-shape controllers" );

    const size_t pieceStride = m_version <= 0x2024 ? 16 : 20;

    if( sec10->stride != DRW_ITEM::SIZE || sec11->stride != pieceStride || sec12->stride != 12 )
        THROW_IO_ERROR( "Invalid PADS copper-shape controller framing" );

    constexpr size_t MAX_COPPER_SHAPE_EDGES = 80;

    // Section 10 is a circular controller. buildOwnerRuns follows its declared count and the
    // serialized owner-to-piece cursors; section 12 vertices start at their physical offset.
    for( const auto& [name, run] : m_ownerRuns )
    {
        if( name.size() < 4 || name.substr( 0, 3 ) != "DRW" )
            continue;
        const size_t ownerStride = m_version <= 0x2022 ? DRW_ITEM_V2022::SIZE : DRW_ITEM::SIZE;

        if( ( run.itemKind & 0xFFFFU ) != 3 )
            continue;
        uint32_t sec11Index = static_cast<uint32_t>( run.pieceStart );

        if( sec11Index >= sec11->count )
            continue;
        int32_t originX = ringI32( *sec10, DRW_ITEM::ROTATION, ownerStride, run.ownerIndex, DRW_ITEM::ORIGIN_X );
        int32_t originY = ringI32( *sec10, DRW_ITEM::ROTATION, ownerStride, run.ownerIndex, DRW_ITEM::ORIGIN_Y );

        // fetchOwnerLoop already strips the duplicate closing point, so its own >= 3 success
        // condition is the true minimum for a valid polygon (a triangle). The previous minEdges
        // of 5 (4 for v2026) was excluding legitimate 4-corner rectangles -- PADS' own corner
        // count includes that closing repeat, so a "5 corner" ASCII COPCLS is a plain rectangle,
        // not a pentagon. Verified against MC4_PLUS_CSHAPE.pcb's DRW43215695/DRW89204466 (both
        // real 4-corner COPCLS rectangles, dropped by the old threshold) and the eight
        // DRW_TAG::COPPER_FILL_B rectangles alongside them.
        std::vector<VECTOR2I> loop;

        if( fetchOwnerLoop( name, MAX_COPPER_SHAPE_EDGES, loop ) )
        {
        }
        else
        {
            // A circular copper fill (PADS' COPCIR piece type) stores exactly two diametrically
            // opposite endpoints -- fetchOwnerLoop above always rejects that shape since it
            // never finds a closing point. The bbox-equality cross-check still applies, now
            // against the circle's own derived extent (center = midpoint, radius = half the
            // point-to-point span): verified against MC4_PLUS_CSHAPE.pcb's DRW9467290, whose
            // derived circle bbox matches its declared header bbox exactly.
            VECTOR2I p0, p1;

            if( !fetchOwnerCirclePoints( name, p0, p1 ) )
                continue;
            const double cx = ( p0.x + p1.x ) / 2.0;
            const double cy = ( p0.y + p1.y ) / 2.0;
            const double radius = std::hypot( p1.x - p0.x, p1.y - p0.y ) / 2.0;

            constexpr int CIRCLE_SEGMENTS = 32;
            loop.clear();

            for( int i = 0; i < CIRCLE_SEGMENTS; ++i )
            {
                double angle = ( 2.0 * M_PI * static_cast<double>( i ) ) / static_cast<double>( CIRCLE_SEGMENTS );
                loop.emplace_back( static_cast<int32_t>( std::lround( cx + radius * std::cos( angle ) ) ),
                                   static_cast<int32_t>( std::lround( cy + radius * std::sin( angle ) ) ) );
            }
        }

        COPPER_SHAPE copper;
        copper.name = name;
        copper.filled = true;

        // Standalone COPPER items store their section-23 net index in the
        // lagged DRW record (owner + 1), at offset +4.  This is the same
        // lag record from which buildOwnerRuns() obtains the geometry cursors.
        // A negative value denotes an unconnected COPPER item.
        const uint32_t lagIndex = ( run.ownerIndex + 1 ) % sec10->count;
        const int32_t  netIndex =
                ringI32( *sec10, DRW_ITEM::ROTATION, ownerStride, lagIndex, 4 );

        if( netIndex >= 0 )
        {
            auto netIt = m_sec23IndexToNet.find( static_cast<uint32_t>( netIndex ) );

            if( netIt != m_sec23IndexToNet.end() )
                copper.net_name = netIt->second;
        }

        size_t   pieceRotation = sec11->totalBytes - ( pieceStride - 8 );
        uint32_t levelIndex = ( sec11Index + 1 ) % sec11->count;
        uint8_t  level = ringU8( *sec11, pieceRotation, pieceStride, levelIndex, 1 );
        copper.width =
                static_cast<double>( ringI32( *sec11, pieceRotation, pieceStride, sec11Index, pieceStride - 8 ) );
        copper.layer = level;

        for( const VECTOR2I& pt : loop )
        {
            int32_t rawX = static_cast<int32_t>( originX + pt.x );
            int32_t rawY = static_cast<int32_t>( originY + pt.y );
            copper.outline.emplace_back( toBasicCoordX( rawX ), toBasicCoordY( rawY ) );
        }

        m_copper_shapes.push_back( std::move( copper ) );
    }
}


void BINARY_PARSER::parseDimensions()
{
    const SDB_SECTION* sec10 = getSection( SECTION::DrwItems );

    if( !sec10 || m_version <= 0x2022 || m_ownerRuns.empty() )
        return;

    // A dimension's leader geometry is the sec12 vertex run of its DIM* DRW owner, laid out in
    // sub-piece order: BASPNT1(2v) BASPNT2(2v) ARWLN1(2v) ARWHD1(4v) ARWLN2(2v) ARWHD2(4v)
    // EXTLN1(2v) EXTLN2(2v). The measurement endpoints are the two BASPNT first points (run rows
    // 0 and 2); the crossbar is the ARWLN1 first point (run row 4). The vertices are absolute
    // design coords (no owner-origin shift).
    //
    // The value-label text lives in a sec8 record bound to the dimension only by anchor
    // proximity, which is unreliable when title-block notes share the dimension layer and
    // overlap the leader extent. We emit only the exact geometry and leave the override text
    // empty, so KiCad recomputes the displayed value from start/end (which equals the PADS value).
    for( uint32_t rec = 0; rec < sec10->count; ++rec )
    {
        std::string name = ringStr( *sec10, DRW_ITEM::ROTATION, DRW_ITEM::SIZE, rec, DRW_ITEM::NAME, 24 );

        if( name.size() < 4 || name.substr( 0, 3 ) != "DIM" )
            continue;
        auto it = m_ownerRuns.find( name );

        if( it == m_ownerRuns.end() )
            continue;
        int32_t startRow = it->second.vertexStart;

        int32_t bp1x = 0, bp1y = 0, bp2x = 0, bp2y = 0, arwx = 0, arwy = 0, attr = 0;

        if( !sec12Vertex( startRow + 0, bp1x, bp1y, attr ) || !sec12Vertex( startRow + 2, bp2x, bp2y, attr )
            || !sec12Vertex( startRow + 4, arwx, arwy, attr ) )
        {
            continue;
        }

        DIMENSION dim;
        dim.name = name;
        dim.x = toBasicCoordX( bp1x );
        dim.y = toBasicCoordY( bp1y );

        POINT pt1{ toBasicCoordX( bp1x ), toBasicCoordY( bp1y ) };
        POINT pt2{ toBasicCoordX( bp2x ), toBasicCoordY( bp2y ) };
        dim.points.push_back( pt1 );
        dim.points.push_back( pt2 );

        // Horizontal vs vertical from the larger BASPNT delta; crossbar_pos is the ARWLN1 first
        // point projected onto the measured axis.
        dim.is_horizontal = std::abs( bp2x - bp1x ) > std::abs( bp2y - bp1y );
        dim.crossbar_pos = dim.is_horizontal ? toBasicCoordY( arwy ) : toBasicCoordX( arwx );

        m_dimensions.push_back( std::move( dim ) );
    }
}


void BINARY_PARSER::computeSec12CleanRows()
{
    m_sec12CleanRows = 0;

    const SDB_SECTION* sec12 = getSection( SECTION::Vertices );

    if( !sec12 )
        THROW_IO_ERROR( "Missing PADS vertex controller" );

    if( sec12->totalBytes != static_cast<uint64_t>( sec12->count ) * 12 )
        THROW_IO_ERROR( "Invalid PADS vertex-controller extent" );

    m_sec12CleanRows = static_cast<int32_t>( sec12->count );
}


uint8_t BINARY_PARSER::ringU8( const SDB_SECTION& aSection, size_t aRotation, size_t aStride, uint32_t aIndex,
                               size_t aField ) const
{
    if( aSection.totalBytes == 0 || aIndex >= aSection.count || aField >= aStride )
        THROW_IO_ERROR( "Invalid PADS circular-controller record access" );

    size_t logical = static_cast<size_t>( aIndex ) * aStride + aField;
    size_t physical = ( aRotation + logical ) % aSection.totalBytes;
    return m_cursor.U8At( aSection.physicalOffset + physical );
}


uint32_t BINARY_PARSER::ringU32( const SDB_SECTION& aSection, size_t aRotation, size_t aStride, uint32_t aIndex,
                                 size_t aField ) const
{
    uint32_t value = 0;

    for( size_t byte = 0; byte < 4; ++byte )
        value |= static_cast<uint32_t>( ringU8( aSection, aRotation, aStride, aIndex, aField + byte ) ) << ( byte * 8 );

    return value;
}


int32_t BINARY_PARSER::ringI32( const SDB_SECTION& aSection, size_t aRotation, size_t aStride, uint32_t aIndex,
                                size_t aField ) const
{
    return static_cast<int32_t>( ringU32( aSection, aRotation, aStride, aIndex, aField ) );
}


std::string BINARY_PARSER::ringStr( const SDB_SECTION& aSection, size_t aRotation, size_t aStride, uint32_t aIndex,
                                    size_t aField, size_t aLength ) const
{
    std::string value;
    value.reserve( aLength );

    for( size_t byte = 0; byte < aLength; ++byte )
    {
        char c = static_cast<char>( ringU8( aSection, aRotation, aStride, aIndex, aField + byte ) );

        if( c == '\0' )
            break;

        value.push_back( c );
    }

    return value;
}


void BINARY_PARSER::buildOwnerRuns()
{
    m_ownerRuns.clear();

    const SDB_SECTION* sec10 = getSection( SECTION::DrwItems );

    if( !sec10 )
        THROW_IO_ERROR( "Missing PADS drawing controller" );

    if( sec10->count == 0 )
        return;

    const size_t stride = m_version <= 0x2022 ? DRW_ITEM_V2022::SIZE : DRW_ITEM::SIZE;
    const size_t nameOffset = m_version <= 0x2022 ? DRW_ITEM_V2022::NAME : DRW_ITEM::NAME;

    if( sec10->totalBytes != static_cast<uint64_t>( sec10->count ) * stride )
        THROW_IO_ERROR( "Invalid PADS drawing-controller extent" );

    for( uint32_t ownerIndex = 0; ownerIndex < sec10->count; ++ownerIndex )
    {
        std::string name = ringStr( *sec10, DRW_ITEM::ROTATION, stride, ownerIndex, nameOffset, stride - nameOffset );

        if( name.empty() || m_ownerRuns.count( name ) )
            continue;
        uint32_t  lagIndex = ( ownerIndex + 1 ) % sec10->count;
        OWNER_RUN run;
        run.pieceStart = ringI32( *sec10, DRW_ITEM::ROTATION, stride, lagIndex, DRW_ITEM::PIECE_START );
        run.vertexStart = ringI32( *sec10, DRW_ITEM::ROTATION, stride, lagIndex, DRW_ITEM::VERTEX_START );
        run.arcStart = ringI32( *sec10, DRW_ITEM::ROTATION, stride, lagIndex, DRW_ITEM::ARC_START );
        run.pieceCount = ringI32( *sec10, DRW_ITEM::ROTATION, stride, lagIndex, DRW_ITEM::PIECE_COUNT );
        run.itemKind = ringU32( *sec10, DRW_ITEM::ROTATION, stride, lagIndex, DRW_ITEM::SUBTYPE_WORD );
        run.ownerIndex = ownerIndex;
        m_ownerRuns.emplace( std::move( name ), run );
    }
}


SDB_RECORD BINARY_PARSER::arcRecordFor( const SDB_SECTION& aArcParameters, int32_t aArcStart, int32_t aAttr,
                                        const char* aWhat ) const
{
    uint64_t arcIndex = static_cast<uint64_t>( aArcStart ) + static_cast<uint32_t>( aAttr );

    if( aArcStart < 0 || arcIndex >= aArcParameters.count
        || aArcParameters.totalBytes != static_cast<uint64_t>( aArcParameters.count ) * 20 )
    {
        THROW_IO_ERROR( wxString::Format( "Invalid PADS %s arc range", aWhat ) );
    }

    return m_sdb.RecordAt( aArcParameters.physicalOffset + arcIndex * 20 );
}


// An arc-parameter record carries only the arc's bounding box, so the center and radius are
// derived from it and the sweep from the two corners' angles about that center. The corners are
// owner-relative, so the returned center is offset back into the same frame the caller emits.
static ARC deriveArc( const SDB_RECORD& aArcRecord, const ARC_VERTEX& aStart, const ARC_VERTEX& aEnd, double aOriginX,
                      double aOriginY )
{
    double xmin = aArcRecord.I32( 0 );
    double ymin = aArcRecord.I32( 4 );
    double xmax = aArcRecord.I32( 8 );
    double ymax = aArcRecord.I32( 12 );
    double centerX = ( xmin + xmax ) / 2.0;
    double centerY = ( ymin + ymax ) / 2.0;
    double startAngle = std::atan2( aStart.y - centerY, aStart.x - centerX ) * 180.0 / M_PI;
    double endAngle = std::atan2( aEnd.y - centerY, aEnd.x - centerX ) * 180.0 / M_PI;

    ARC arc{};
    arc.cx = centerX + aOriginX;
    arc.cy = centerY + aOriginY;
    arc.radius = ( xmax - xmin ) / 2.0;
    arc.start_angle = startAngle;
    arc.delta_angle = EDA_ANGLE( endAngle - startAngle, DEGREES_T ).Normalize180().AsDegrees();

    return arc;
}



// Section-10 PARTDECAL owners use the same piece/vertex/arc pools as board drawings,
// but their vertices are decal-local coordinates. Section-13 +16 packs the exact
// PADS arc begin/sweep angles as signed tenths of a degree; keep them so major arcs
// (for example CON_BNC's 302.7 degree arc) are not collapsed to their minor solution.
static ARC deriveDecalArc( const SDB_RECORD& aArcRecord )
{
    double xmin = aArcRecord.I32( 0 );
    double ymin = aArcRecord.I32( 4 );
    double xmax = aArcRecord.I32( 8 );
    double ymax = aArcRecord.I32( 12 );
    uint32_t packedAngles = aArcRecord.U32( 16 );
    int16_t  startTenths = static_cast<int16_t>( packedAngles & 0xFFFFU );
    int16_t  deltaTenths = static_cast<int16_t>( ( packedAngles >> 16 ) & 0xFFFFU );

    ARC arc{};
    arc.cx = ( xmin + xmax ) / 2.0;
    arc.cy = ( ymin + ymax ) / 2.0;
    arc.radius = ( xmax - xmin ) / 2.0;
    arc.start_angle = static_cast<double>( startTenths ) / 10.0;
    arc.delta_angle = static_cast<double>( deltaTenths ) / 10.0;
    return arc;
}


void BINARY_PARSER::parseDecalGraphics()
{
    const SDB_SECTION* pieces = getSection( SECTION::GraphicPieces );
    const SDB_SECTION* vertices = getSection( SECTION::Vertices );
    const SDB_SECTION* arcParameters = getSection( SECTION::DecalLibrary );

    if( !pieces || !vertices || !arcParameters )
        THROW_IO_ERROR( "Missing PADS decal graphic controllers" );

    if( pieces->count == 0 )
        return;

    const size_t pieceStride = m_version <= 0x2024 ? 16 : 20;
    const size_t pieceHead = pieceStride - 8;
    const size_t cornerField = pieceStride - 4;
    const size_t pieceRotation = pieces->totalBytes - pieceHead;

    if( pieces->totalBytes != static_cast<uint64_t>( pieces->count ) * pieceStride
        || vertices->totalBytes != static_cast<uint64_t>( vertices->count ) * 12
        || arcParameters->totalBytes != static_cast<uint64_t>( arcParameters->count ) * 20 )
    {
        THROW_IO_ERROR( "Invalid PADS decal graphic-controller framing" );
    }

    for( const auto& [name, run] : m_ownerRuns )
    {
        if( ( run.itemKind & 0xFFFFU ) != 2 || run.pieceCount <= 0 || run.pieceStart < 0
            || run.vertexStart < 0 )
        {
            continue;
        }

        auto decalIt = m_decals.find( name );

        if( decalIt == m_decals.end() )
            continue;
        if( static_cast<uint64_t>( run.pieceStart ) + static_cast<uint64_t>( run.pieceCount ) > pieces->count )
            THROW_IO_ERROR( wxString::Format( "Invalid PADS decal piece range (%s)", name.c_str() ) );

        PART_DECAL& decal = decalIt->second;
        int32_t     vertexCursor = run.vertexStart;

        for( int32_t piece = 0; piece < run.pieceCount; ++piece )
        {
            uint32_t pieceIndex = static_cast<uint32_t>( run.pieceStart + piece );
            uint32_t nextIndex = ( pieceIndex + 1 ) % pieces->count;
            int32_t  corners = ringI32( *pieces, pieceRotation, pieceStride, pieceIndex, cornerField );

            if( corners < 1
                || static_cast<uint64_t>( vertexCursor ) + static_cast<uint64_t>( corners ) > vertices->count )
            {
                THROW_IO_ERROR( wxString::Format( "Invalid PADS decal vertex range (%s piece %d)",
                                                  name.c_str(), piece ) );
            }

            std::vector<ARC_VERTEX> decoded;
            decoded.reserve( static_cast<size_t>( corners ) );

            for( int32_t corner = 0; corner < corners; ++corner )
            {
                SDB_RECORD record = m_sdb.RecordAt( vertices->physicalOffset
                                                    + static_cast<uint32_t>( vertexCursor + corner ) * 12 );
                decoded.push_back( { record.I32( 0 ), record.I32( 4 ), record.I32( 8 ) } );
            }

            vertexCursor += corners;

            uint8_t kind = ringU8( *pieces, pieceRotation, pieceStride, nextIndex, 0 );

            // Ordinary footprint drafting plus PADS footprint keepouts.  KPTCLS/KPTCIR
            // use the same vertex pool; their +4 piece word is the restriction mask.
            if( kind != 0 && kind != 1 && kind != 2 && kind != 10 && kind != 11 )
                continue;
            DECAL_ITEM item;
            item.type = kind == 0  ? "OPEN"
                        : kind == 1  ? "CLOSED"
                        : kind == 2  ? "CIRCLE"
                        : kind == 10 ? "KPTCLS"
                                     : "KPTCIR";
            item.width = static_cast<double>(
                    ringI32( *pieces, pieceRotation, pieceStride, pieceIndex, pieceStride - 8 ) );

            int rawLayer = static_cast<int>( ringU8( *pieces, pieceRotation, pieceStride, nextIndex, 1 ) );
            item.layer = rawLayer >= 128 ? rawLayer - 256 : rawLayer;

            if( kind == 10 || kind == 11 )
            {
                constexpr uint32_t KNOWN_RESTRICTIONS = 0x01U | 0x02U | 0x04U | 0x08U | 0x10U | 0x40U;
                uint32_t restrictionMask = ringU32( *pieces, pieceRotation, pieceStride, nextIndex, 4 );

                if( restrictionMask & ~KNOWN_RESTRICTIONS )
                {
                    THROW_IO_ERROR( wxString::Format( "Unknown PADS decal keepout restriction mask 0x%X",
                                                      restrictionMask ) );
                }

                if( restrictionMask & 0x01U ) item.restrictions += 'P';
                if( restrictionMask & 0x02U ) item.restrictions += 'R';
                if( restrictionMask & 0x04U ) item.restrictions += 'C';
                if( restrictionMask & 0x08U ) item.restrictions += 'V';
                if( restrictionMask & 0x10U ) item.restrictions += 'T';
                if( restrictionMask & 0x40U ) item.restrictions += 'A';
            }

            if( kind == 2 || kind == 11 )
            {
                if( decoded.size() == 2 )
                {
                    item.points.emplace_back( static_cast<double>( decoded[0].x ),
                                              static_cast<double>( decoded[0].y ) );
                    item.points.emplace_back( static_cast<double>( decoded[1].x ),
                                              static_cast<double>( decoded[1].y ) );
                    decal.items.push_back( std::move( item ) );
                }

                continue;
            }

            for( size_t index = 0; index < decoded.size(); ++index )
            {
                const ARC_VERTEX& vertex = decoded[index];

                if( index > 0 && decoded[index - 1].attr >= 0 )
                {
                    SDB_RECORD arcRecord =
                            arcRecordFor( *arcParameters, run.arcStart, decoded[index - 1].attr, "decal" );
                    item.points.emplace_back( static_cast<double>( vertex.x ), static_cast<double>( vertex.y ),
                                              deriveDecalArc( arcRecord ) );
                }
                else
                {
                    item.points.emplace_back( static_cast<double>( vertex.x ), static_cast<double>( vertex.y ) );
                }
            }

            bool closedWithoutRepeatedPoint = ( kind == 1 || kind == 10 ) && decoded.size() >= 3
                    && ( decoded.front().x != decoded.back().x || decoded.front().y != decoded.back().y );

            if( closedWithoutRepeatedPoint && decoded.back().attr >= 0 && !item.points.empty() )
            {
                SDB_RECORD arcRecord = arcRecordFor( *arcParameters, run.arcStart, decoded.back().attr, "decal" );
                item.points.front() = ARC_POINT( item.points.front().x, item.points.front().y,
                                                deriveDecalArc( arcRecord ) );
            }

            decal.items.push_back( std::move( item ) );
        }
    }

    // PADS cloned decals can change padstacks without duplicating their graphic
    // piece owners. Section-14 +76 then points back to the source decal index.
    // Inherit only the drawn items; the clone keeps its own pads and terminals.
    // Binary decal graphics aliases v1.17.
    if( m_version >= 0x2025 )
    {
        const SDB_SECTION* headers = getSection( SECTION::DecalHeader );
        constexpr size_t recordSize = 112;
        constexpr size_t graphicOwnerOffset = 76;

        if( !headers || headers->count != m_decalNameTable.size()
            || static_cast<uint64_t>( headers->count ) * recordSize > headers->totalBytes )
        {
            THROW_IO_ERROR( "Invalid PADS decal graphics alias table" );
        }

        for( size_t index = 0; index < m_decalNameTable.size(); ++index )
        {
            const std::string& name = m_decalNameTable[index];

            if( name.empty() )
                continue;
            auto target = m_decals.find( name );

            if( target == m_decals.end() || !target->second.items.empty() )
                continue;
            SDB_RECORD header = m_sdb.RecordAt(
                    headers->physicalOffset + static_cast<uint32_t>( index * recordSize ) );
            int32_t sourceIndex = header.I32( graphicOwnerOffset );

            if( sourceIndex < 0 || static_cast<size_t>( sourceIndex ) >= m_decalNameTable.size()
                || static_cast<size_t>( sourceIndex ) == index )
            {
                continue;
            }

            auto source = m_decals.find( m_decalNameTable[static_cast<size_t>( sourceIndex )] );

            if( source != m_decals.end() && !source->second.items.empty() )
                target->second.items = source->second.items;
        }
    }
}


void BINARY_PARSER::parseBoardOutlineDirect()
{
    const SDB_SECTION* owners = getSection( SECTION::DrwItems );
    const SDB_SECTION* pieces = getSection( SECTION::GraphicPieces );
    const SDB_SECTION* vertices = getSection( SECTION::Vertices );
    const SDB_SECTION* arcParameters = getSection( SECTION::DecalLibrary );

    if( !owners || !pieces || !vertices || !arcParameters )
        THROW_IO_ERROR( "Missing PADS outline controllers" );

    const size_t ownerStride = m_version <= 0x2022 ? DRW_ITEM_V2022::SIZE : DRW_ITEM::SIZE;
    const size_t pieceStride = m_version <= 0x2024 ? 16 : 20;
    const size_t pieceHead = pieceStride == 16 ? 8 : 12;
    const size_t cornerField = pieceStride == 16 ? 12 : 16;
    const size_t originXField = ownerStride == DRW_ITEM_V2022::SIZE ? DRW_ITEM_V2022::ORIGIN_X : DRW_ITEM::ORIGIN_X;
    const size_t originYField = originXField + 4;
    const size_t pieceRotation = pieces->totalBytes - pieceHead;

    for( const auto& [name, run] : m_ownerRuns )
    {
        if( ( run.itemKind & 0xFFFFU ) != 1 || run.pieceCount <= 0 || run.pieceStart < 0 || run.vertexStart < 0 )
            continue;
        if( static_cast<uint64_t>( run.pieceStart ) + static_cast<uint64_t>( run.pieceCount ) > pieces->count )
            THROW_IO_ERROR( "Invalid PADS board-outline piece range" );

        int32_t originX = ringI32( *owners, DRW_ITEM::ROTATION, ownerStride, run.ownerIndex, originXField );
        int32_t originY = ringI32( *owners, DRW_ITEM::ROTATION, ownerStride, run.ownerIndex, originYField );
        int32_t vertexCursor = run.vertexStart;

        for( int32_t piece = 0; piece < run.pieceCount; ++piece )
        {
            uint32_t pieceIndex = static_cast<uint32_t>( run.pieceStart + piece );
            int32_t  corners = ringI32( *pieces, pieceRotation, pieceStride, pieceIndex, cornerField );

            if( corners < 1
                || static_cast<uint64_t>( vertexCursor ) + static_cast<uint64_t>( corners ) > vertices->count )
                THROW_IO_ERROR( "Invalid PADS board-outline vertex range" );

            std::vector<ARC_VERTEX> decoded;
            decoded.reserve( static_cast<size_t>( corners ) );

            for( int32_t corner = 0; corner < corners; ++corner )
            {
                size_t     offset = vertices->physicalOffset + static_cast<size_t>( vertexCursor + corner ) * 12;
                SDB_RECORD record = m_sdb.RecordAt( offset );
                decoded.push_back( { record.I32( 0 ), record.I32( 4 ), record.I32( 8 ) } );
            }

            vertexCursor += corners;

            POLYLINE outline;
            outline.layer = 1;
            outline.width =
                    static_cast<double>( ringI32( *pieces, pieceRotation, pieceStride, pieceIndex, pieceStride - 8 ) );
            outline.closed = decoded.size() >= 3 && decoded.front().x == decoded.back().x
                             && decoded.front().y == decoded.back().y;

            for( size_t index = 0; index < decoded.size(); ++index )
            {
                const ARC_VERTEX& vertex = decoded[index];
                double            rawX = static_cast<double>( vertex.x ) + originX;
                double            rawY = static_cast<double>( vertex.y ) + originY;

                if( index > 0 && decoded[index - 1].attr >= 0 )
                {
                    SDB_RECORD arcRecord =
                            arcRecordFor( *arcParameters, run.arcStart, decoded[index - 1].attr, "board-outline" );

                    outline.points.emplace_back( rawX, rawY,
                                                 deriveArc( arcRecord, decoded[index - 1], vertex, originX, originY ) );
                }
                else
                {
                    outline.points.emplace_back( rawX, rawY );
                }
            }

            m_boardOutlines.push_back( std::move( outline ) );
        }
    }
}


void BINARY_PARSER::parseGraphicLines()
{
    const SDB_SECTION* owners = getSection( SECTION::DrwItems );
    const SDB_SECTION* pieces = getSection( SECTION::GraphicPieces );
    const SDB_SECTION* vertices = getSection( SECTION::Vertices );
    const SDB_SECTION* arcParameters = getSection( SECTION::DecalLibrary );

    if( !owners || !pieces || !vertices || !arcParameters )
        THROW_IO_ERROR( "Missing PADS graphic controllers" );

    const size_t ownerStride = m_version <= 0x2022 ? DRW_ITEM_V2022::SIZE : DRW_ITEM::SIZE;
    const size_t pieceStride = m_version <= 0x2024 ? 16 : 20;
    const size_t pieceHead = pieceStride - 8;
    const size_t cornerField = pieceStride - 4;
    const size_t originXField = ownerStride == DRW_ITEM_V2022::SIZE ? DRW_ITEM_V2022::ORIGIN_X : DRW_ITEM::ORIGIN_X;
    const size_t originYField = originXField + 4;
    const size_t pieceRotation = pieces->totalBytes - pieceHead;

    if( vertices->totalBytes != static_cast<uint64_t>( vertices->count ) * 12
        || arcParameters->totalBytes != static_cast<uint64_t>( arcParameters->count ) * 20 )
    {
        THROW_IO_ERROR( "Invalid PADS graphic-controller framing" );
    }

    for( const auto& [name, run] : m_ownerRuns )
    {
        if( ( run.itemKind & 0xFFFFU ) != 0 || name.compare( 0, 3, "DRW" ) != 0 || run.pieceCount <= 0
            || run.pieceStart < 0 || run.vertexStart < 0 )
        {
            continue;
        }

        if( static_cast<uint64_t>( run.pieceStart ) + static_cast<uint64_t>( run.pieceCount ) > pieces->count )
            THROW_IO_ERROR( "Invalid PADS graphic piece range" );

        int32_t originX = ringI32( *owners, DRW_ITEM::ROTATION, ownerStride, run.ownerIndex, originXField );
        int32_t originY = ringI32( *owners, DRW_ITEM::ROTATION, ownerStride, run.ownerIndex, originYField );
        int32_t vertexCursor = run.vertexStart;

        for( int32_t piece = 0; piece < run.pieceCount; ++piece )
        {
            uint32_t pieceIndex = static_cast<uint32_t>( run.pieceStart + piece );
            int32_t  corners = ringI32( *pieces, pieceRotation, pieceStride, pieceIndex, cornerField );

            if( corners < 1
                || static_cast<uint64_t>( vertexCursor ) + static_cast<uint64_t>( corners ) > vertices->count )
            {
                THROW_IO_ERROR( wxString::Format( "Invalid PADS graphic vertex range (%s piece %d, start %d, "
                                                  "corners %d, count %u)",
                                                  name.c_str(), piece, vertexCursor, corners, vertices->count ) );
            }

            GRAPHIC_LINE graphic;
            graphic.name = name;
            graphic.width = ringI32( *pieces, pieceRotation, pieceStride, pieceIndex, pieceStride - 8 );
            graphic.layer = ringU8( *pieces, pieceRotation, pieceStride, ( pieceIndex + 1 ) % pieces->count, 1 );
            graphic.points.reserve( static_cast<size_t>( corners ) );

            std::vector<ARC_VERTEX> decoded;
            decoded.reserve( static_cast<size_t>( corners ) );

            for( int32_t corner = 0; corner < corners; ++corner )
            {
                SDB_RECORD record = m_sdb.RecordAt( vertices->physicalOffset
                                                    + static_cast<uint32_t>( vertexCursor + corner ) * 12 );
                decoded.push_back( { record.I32( 0 ), record.I32( 4 ), record.I32( 8 ) } );
            }

            vertexCursor += corners;
            graphic.closed = decoded.size() >= 3 && decoded.front().x == decoded.back().x
                             && decoded.front().y == decoded.back().y;

            uint8_t pieceType = ringU8( *pieces, pieceRotation, pieceStride, ( pieceIndex + 1 ) % pieces->count, 0 );

            if( pieceType == 2 && decoded.size() == 2 )
            {
                double centerX = ( decoded[0].x + decoded[1].x ) / 2.0 + originX;
                double centerY = ( decoded[0].y + decoded[1].y ) / 2.0 + originY;
                double radius = std::hypot( decoded[1].x - decoded[0].x, decoded[1].y - decoded[0].y ) / 2.0;
                ARC    arc{};
                arc.cx = centerX;
                arc.cy = centerY;
                arc.radius = radius;
                arc.start_angle = 0.0;
                arc.delta_angle = 360.0;
                graphic.closed = true;
                graphic.points.emplace_back( centerX + radius, centerY, arc );
                m_graphicLines.push_back( std::move( graphic ) );
                continue;
            }

            for( size_t index = 0; index < decoded.size(); ++index )
            {
                const ARC_VERTEX& vertex = decoded[index];
                double            rawX = static_cast<double>( vertex.x ) + originX;
                double            rawY = static_cast<double>( vertex.y ) + originY;

                if( index > 0 && decoded[index - 1].attr >= 0 )
                {
                    SDB_RECORD arcRecord =
                            arcRecordFor( *arcParameters, run.arcStart, decoded[index - 1].attr, "graphic" );

                    graphic.points.emplace_back( rawX, rawY,
                                                 deriveArc( arcRecord, decoded[index - 1], vertex, originX, originY ) );
                }
                else
                {
                    graphic.points.emplace_back( rawX, rawY );
                }
            }

            m_graphicLines.push_back( std::move( graphic ) );
        }
    }
}


bool BINARY_PARSER::sec12Vertex( int32_t aRow, int32_t& aX, int32_t& aY, int32_t& aAttr ) const
{
    const SDB_SECTION* sec12 = getSection( SECTION::Vertices );

    if( !sec12 || aRow < 0 || aRow >= m_sec12CleanRows )
        return false;

    if( sec12->physicalOffset + static_cast<size_t>( aRow + 1 ) * 12 > m_data.size() )
        return false;

    SDB_RECORD rec = m_sdb.RecordAt( sec12->physicalOffset + static_cast<uint32_t>( aRow ) * 12 );
    aX = rec.I32( 0 );
    aY = rec.I32( 4 );
    aAttr = rec.I32( 8 );
    return true;
}


bool BINARY_PARSER::fetchOwnerLoop( const std::string& aName, size_t aMaxVerts, std::vector<VECTOR2I>& aOut ) const
{
    aOut.clear();

    auto it = m_ownerRuns.find( aName );

    if( it == m_ownerRuns.end() )
        return false;

    const SDB_SECTION* pieces = getSection( SECTION::GraphicPieces );

    if( !pieces || it->second.pieceCount < 1 || it->second.pieceStart < 0 )
        return false;

    size_t  pieceStride = m_version <= 0x2024 ? 16 : 20;
    size_t  pieceHead = pieceStride == 16 ? 8 : 12;
    size_t  cornerField = pieceStride == 16 ? 12 : 16;
    size_t  pieceRotation = pieces->totalBytes - pieceHead;
    int32_t corners =
            ringI32( *pieces, pieceRotation, pieceStride, static_cast<uint32_t>( it->second.pieceStart ), cornerField );

    if( corners < 4 || static_cast<size_t>( corners ) > aMaxVerts + 1 )
        return false;

    int32_t startRow = it->second.vertexStart;

    int32_t firstX = 0;
    int32_t firstY = 0;
    int32_t attr = 0;

    if( !sec12Vertex( startRow, firstX, firstY, attr ) )
        return false;

    for( int32_t corner = 0; corner < corners - 1; ++corner )
    {
        int32_t x = 0;
        int32_t y = 0;

        if( !sec12Vertex( startRow + corner, x, y, attr ) )
            return false;

        aOut.emplace_back( x, y );
    }

    int32_t lastX = 0;
    int32_t lastY = 0;

    if( !sec12Vertex( startRow + corners - 1, lastX, lastY, attr ) || lastX != firstX || lastY != firstY )
    {
        aOut.clear();
        return false;
    }

    return true;
}


bool BINARY_PARSER::fetchOwnerCirclePoints( const std::string& aName, VECTOR2I& aP0, VECTOR2I& aP1 ) const
{
    auto it = m_ownerRuns.find( aName );

    if( it == m_ownerRuns.end() )
        return false;

    const SDB_SECTION* pieces = getSection( SECTION::GraphicPieces );

    if( !pieces || it->second.pieceCount < 1 || it->second.pieceStart < 0 )
        return false;

    size_t pieceStride = m_version <= 0x2024 ? 16 : 20;
    size_t pieceHead = pieceStride == 16 ? 8 : 12;
    size_t cornerField = pieceStride == 16 ? 12 : 16;
    size_t pieceRotation = pieces->totalBytes - pieceHead;

    if( ringI32( *pieces, pieceRotation, pieceStride, static_cast<uint32_t>( it->second.pieceStart ), cornerField )
        != 2 )
    {
        return false;
    }

    int32_t startRow = it->second.vertexStart;

    int32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0, attr = 0;

    if( !sec12Vertex( startRow, x0, y0, attr ) || !sec12Vertex( startRow + 1, x1, y1, attr ) )
        return false;

    if( x0 == x1 && y0 == y1 )
        return false;

    aP0 = VECTOR2I( x0, y0 );
    aP1 = VECTOR2I( x1, y1 );
    return true;
}


void BINARY_PARSER::parseKeepouts()
{
    const SDB_SECTION* sec10 = getSection( SECTION::DrwItems );
    const SDB_SECTION* sec12 = getSection( SECTION::Vertices );

    if( m_version <= 0x2022 )
        return;

    if( !sec10 || !sec12 )
        THROW_IO_ERROR( "Missing PADS keepout controllers" );

    if( sec10->stride < DRW_ITEM::SIZE || sec12->stride < 12 )
        THROW_IO_ERROR( "Invalid PADS keepout-controller framing" );

    struct Owner
    {
        std::string name;
        int32_t     originX = 0;
        int32_t     originY = 0;
        int64_t     minX = 0;
        int64_t     minY = 0;
        int64_t     maxX = 0;
        int64_t     maxY = 0;
    };

    std::vector<Owner> owners;

    for( const auto& [name, run] : m_ownerRuns )
    {
        if( ( run.itemKind & 0xFFFFU ) != 10 )
            continue;
        Owner owner;
        owner.name = name;
        owner.originX = ringI32( *sec10, DRW_ITEM::ROTATION, DRW_ITEM::SIZE, run.ownerIndex, DRW_ITEM::ORIGIN_X );
        owner.originY = ringI32( *sec10, DRW_ITEM::ROTATION, DRW_ITEM::SIZE, run.ownerIndex, DRW_ITEM::ORIGIN_Y );
        owner.minX = static_cast<int64_t>( ringI32( *sec10, DRW_ITEM::ROTATION, DRW_ITEM::SIZE, run.ownerIndex,
                                                    DRW_ITEM::BBOX_MIN_X ) )
                     - owner.originX;
        owner.minY = static_cast<int64_t>( ringI32( *sec10, DRW_ITEM::ROTATION, DRW_ITEM::SIZE, run.ownerIndex,
                                                    DRW_ITEM::BBOX_MIN_Y ) )
                     - owner.originY;
        owner.maxX = static_cast<int64_t>( ringI32( *sec10, DRW_ITEM::ROTATION, DRW_ITEM::SIZE, run.ownerIndex,
                                                    DRW_ITEM::BBOX_MAX_X ) )
                     - owner.originX;
        owner.maxY = static_cast<int64_t>( ringI32( *sec10, DRW_ITEM::ROTATION, DRW_ITEM::SIZE, run.ownerIndex,
                                                    DRW_ITEM::BBOX_MAX_Y ) )
                     - owner.originY;

        owners.push_back( std::move( owner ) );
    }

    if( owners.empty() )
        return;

    constexpr size_t MAX_KEEP_OUT_VERTICES = 80;

    for( const Owner& owner : owners )
    {
        KEEPOUT keepout;
        keepout.type = KEEPOUT_TYPE::ALL;

        // The owner's vertexStart cursor anchors a contiguous run in sec12 that closes back to
        // its first vertex. Vertices are design coordinates; add the DRW raw origin to get RAW.
        std::vector<VECTOR2I> structuralLoop;

        if( fetchOwnerLoop( owner.name, MAX_KEEP_OUT_VERTICES, structuralLoop ) )
        {
            for( const VECTOR2I& vertex : structuralLoop )
            {
                int32_t rawX = owner.originX + static_cast<int32_t>( vertex.x );
                int32_t rawY = owner.originY + static_cast<int32_t>( vertex.y );
                keepout.outline.emplace_back( toBasicCoordX( rawX ), toBasicCoordY( rawY ) );
            }

            m_keepouts.push_back( std::move( keepout ) );
            continue;
        }

        // A circle keepout has a degenerate (2-point) sec12 run that does not close. Its geometry
        // is the owner record's +96..+108 bbox: center = midpoint, radius = (xmax - xmin) / 2.
        int64_t spanX = owner.maxX - owner.minX;
        int64_t spanY = owner.maxY - owner.minY;

        if( spanX <= 0 || spanX != spanY )
            continue;
        constexpr int ELLIPSE_SEGMENTS = 32;
        double        cx = static_cast<double>( owner.minX + owner.maxX ) / 2.0;
        double        cy = static_cast<double>( owner.minY + owner.maxY ) / 2.0;
        double        radius = static_cast<double>( spanX ) / 2.0;

        for( int i = 0; i < ELLIPSE_SEGMENTS; ++i )
        {
            double  angle = ( 2.0 * M_PI * static_cast<double>( i ) ) / static_cast<double>( ELLIPSE_SEGMENTS );
            int32_t rawX = owner.originX + static_cast<int32_t>( std::lround( cx + radius * std::cos( angle ) ) );
            int32_t rawY = owner.originY + static_cast<int32_t>( std::lround( cy + radius * std::sin( angle ) ) );
            keepout.outline.emplace_back( toBasicCoordX( rawX ), toBasicCoordY( rawY ) );
        }

        m_keepouts.push_back( std::move( keepout ) );
    }
}




void BINARY_PARSER::parseCopperPours()
{
    // Section 52: pour-family owners, 88 bytes each.
    // Section 53: piece descriptors, 16 bytes each.
    // Section 54: corner coordinates, 8 bytes each.
    // Section 55: arc descriptors, 16 bytes each:
    //
    //   +0  i32 center X
    //   +4  i32 center Y
    //   +8  u32 start-corner index within the current piece
    //   +12 packed angles:
    //         low  int16 = begin angle in tenths of a degree
    //         high int16 = sweep angle in tenths of a degree
    //
    // Piece +0 = corner count, +4 = arc count.
    // Owner +8 is the first section-55 record for that owner's pieces.
    //
    // Owner types at +87:
    //   0x32 POUROUT
    //   0x33 HATOUT
    //   0x34 VOIDOUT
    //   0x35 PADTHERM
    //   0x36 VIATHERM
    static constexpr size_t OWNER_SIZE = 88;
    static constexpr size_t PIECE_SIZE = 16;
    static constexpr size_t VERTEX_SIZE = 8;
    static constexpr size_t ARC_SIZE = 16;

    static constexpr uint8_t TYPE_POUROUT = 0x32;
    static constexpr uint8_t TYPE_HATOUT = 0x33;
    static constexpr uint8_t TYPE_VOIDOUT = 0x34;

    struct POUR_OWNER
    {
        uint32_t    pieceStart = 0;
        uint32_t    vertexStart = 0;
        uint32_t    arcStart = 0;
        uint32_t    pieceCount = 0;
        int32_t     rawX = 0;
        int32_t     rawY = 0;
        int32_t     childOrNextVoid = -1;
        int32_t     childOrNextHat = -1;
        uint8_t     type = 0;
        std::string name;
        std::string netName;
    };

    const SDB_SECTION* sec52 = getSection( SECTION::PourTokensA );
    const SDB_SECTION* sec53 = getSection( SECTION::PourTokensB );
    const SDB_SECTION* sec54 = getSection( SECTION::PourTokensC );
    const SDB_SECTION* sec55 = getSection( SECTION::PourTokensD );

    if( !sec52 || !sec53 || !sec54 || !sec55 )
        THROW_IO_ERROR( "Missing PADS copper-pour controllers" );

    if( sec52->physicalBytes != sec52->count * OWNER_SIZE
        || sec53->physicalBytes != sec53->count * PIECE_SIZE
        || sec54->physicalBytes != sec54->count * VERTEX_SIZE
        || sec55->physicalBytes != sec55->count * ARC_SIZE )
    {
        THROW_IO_ERROR( "Invalid PADS copper-pour controller framing" );
    }

    std::vector<POUR_OWNER> owners;
    owners.reserve( sec52->count );

    for( uint32_t index = 0; index < sec52->count; ++index )
    {
        const size_t offset = sec52->physicalOffset + static_cast<size_t>( index ) * OWNER_SIZE;

        POUR_OWNER owner;
        owner.pieceStart = m_cursor.U32At( offset );
        owner.vertexStart = m_cursor.U32At( offset + 4 );
        owner.arcStart = m_cursor.U32At( offset + 8 );
        owner.childOrNextVoid = m_cursor.I32At( offset + 12 );
        owner.childOrNextHat = m_cursor.I32At( offset + 16 );
        owner.rawX = m_cursor.I32At( offset + 24 );
        owner.rawY = m_cursor.I32At( offset + 28 );
        owner.pieceCount = m_cursor.U32At( offset + 64 );
        owner.name = m_cursor.StringAt( offset + 70, 14 );
        owner.type = m_cursor.U8At( offset + 87 );

        if( owner.type == TYPE_POUROUT )
        {
            uint32_t netIndex = m_cursor.U32At( offset + 12 );

            if( auto netIt = m_sec23IndexToNet.find( netIndex );
                netIt != m_sec23IndexToNet.end() )
            {
                owner.netName = netIt->second;
            }
        }

        owners.push_back( std::move( owner ) );
    }

    // Resolve HATOUT -> POUROUT ownership.
    std::map<uint32_t, std::string> parentName;

    for( uint32_t pourIndex = 0; pourIndex < owners.size(); ++pourIndex )
    {
        const POUR_OWNER& pourOwner = owners[pourIndex];

        if( pourOwner.type != TYPE_POUROUT || pourOwner.name.empty() )
            continue;
        int32_t child = pourOwner.childOrNextHat;
        std::set<uint32_t> visited;

        while( child >= 0 && static_cast<uint32_t>( child ) < owners.size() )
        {
            uint32_t childIndex = static_cast<uint32_t>( child );

            if( !visited.insert( childIndex ).second )
                break;

            const POUR_OWNER& hatOwner = owners[childIndex];

            if( hatOwner.type != TYPE_HATOUT )
                break;

            parentName[childIndex] = pourOwner.name;

            int32_t next = hatOwner.childOrNextHat;

            if( next == child )
                break;

            child = next;
        }
    }

    // Resolve VOIDOUT -> HATOUT ownership.
    for( uint32_t hatIndex = 0; hatIndex < owners.size(); ++hatIndex )
    {
        const POUR_OWNER& hatOwner = owners[hatIndex];

        if( hatOwner.type != TYPE_HATOUT || !parentName.count( hatIndex ) )
            continue;
        int32_t child = hatOwner.childOrNextVoid;
        std::set<uint32_t> visited;

        while( child >= 0 && static_cast<uint32_t>( child ) < owners.size() )
        {
            uint32_t childIndex = static_cast<uint32_t>( child );

            if( !visited.insert( childIndex ).second )
                break;

            const POUR_OWNER& voidOwner = owners[childIndex];

            if( voidOwner.type != TYPE_VOIDOUT )
                break;

            parentName[childIndex] = hatOwner.name;

            int32_t next = voidOwner.childOrNextVoid;

            if( next == child )
                break;

            child = next;
        }
    }

    auto appendOwnerGeometry =
            [&]( uint32_t ownerIndex )
            {
                const POUR_OWNER& owner = owners[ownerIndex];

                const bool isPour = owner.type == TYPE_POUROUT;
                const bool isHat = owner.type == TYPE_HATOUT;
                const bool isVoid = owner.type == TYPE_VOIDOUT;

                if( !isPour && !isHat && !isVoid )
                    return;

                if( owner.name.empty() )
                    return;

                if( !isPour && !parentName.count( ownerIndex ) )
                    return;

                uint32_t vertexIndex = owner.vertexStart;
                uint32_t arcIndex = owner.arcStart;

                for( uint32_t pieceOrdinal = 0; pieceOrdinal < owner.pieceCount; ++pieceOrdinal )
                {
                    const uint32_t pieceIndex = owner.pieceStart + pieceOrdinal;

                    if( pieceIndex >= sec53->count )
                        THROW_IO_ERROR( "Invalid PADS copper-pour piece range" );

                    const size_t pieceOff =
                            sec53->physicalOffset + static_cast<size_t>( pieceIndex ) * PIECE_SIZE;

                    uint32_t cornerCount = m_cursor.U32At( pieceOff );
                    uint32_t arcCount = m_cursor.U32At( pieceOff + 4 );
                    int32_t  width = m_cursor.I32At( pieceOff + 8 );
                    uint8_t  pieceType = m_cursor.U8At( pieceOff + 12 );
                    uint8_t  layer = m_cursor.U8At( pieceOff + 13 );

                    if( cornerCount == 0 || vertexIndex > sec54->count
                        || cornerCount > sec54->count - vertexIndex )
                    {
                        THROW_IO_ERROR( "Invalid PADS copper-pour vertex range" );
                    }

                    if( arcIndex > sec55->count || arcCount > sec55->count - arcIndex )
                        THROW_IO_ERROR( "Invalid PADS copper-pour arc range" );

                    const size_t vOff =
                            sec54->physicalOffset + static_cast<size_t>( vertexIndex ) * VERTEX_SIZE;

                    POUR pour;
                    pour.name = owner.name;
                    pour.net_name = isPour ? owner.netName : std::string();
                    pour.owner_pour = isPour ? owner.name : parentName[ownerIndex];
                    pour.width = static_cast<double>( width );
                    pour.layer = static_cast<int>( layer );

                    if( isHat )
                        pour.style = POUR_STYLE::HATCHED;
                    else if( isVoid )
                    {
                        pour.style = POUR_STYLE::VOIDOUT;
                        pour.is_cutout = true;
                    }

                    auto rawPoint =
                            [&]( uint32_t aVertex )
                            {
                                const size_t aVertexOffset =
                                        vOff + static_cast<size_t>( aVertex ) * VERTEX_SIZE;

                                int32_t x = m_cursor.I32At( aVertexOffset );
                                int32_t y = m_cursor.I32At( aVertexOffset + 4 );

                                // POUROUT corners/arc centers use the owner's local coordinate
                                // frame. Cached fill HATOUT/VOIDOUT is already in raw board space.
                                if( isPour )
                                {
                                    x += owner.rawX;
                                    y += owner.rawY;
                                }

                                return VECTOR2I( x, y );
                            };

                    if( pieceType == 0x33 && cornerCount == 2 )
                    {
                        // CIRCLE/CIRCUT: two diametrically opposite endpoints.
                        VECTOR2I p0 = rawPoint( 0 );
                        VECTOR2I p1 = rawPoint( 1 );

                        double cx = ( static_cast<double>( p0.x ) + p1.x ) / 2.0;
                        double cy = ( static_cast<double>( p0.y ) + p1.y ) / 2.0;
                        double radius =
                                std::hypot( static_cast<double>( p1.x ) - p0.x,
                                            static_cast<double>( p1.y ) - p0.y ) / 2.0;

                        ARC arc{};
                        arc.cx = toBasicCoordX( static_cast<int32_t>( std::lround( cx ) ) );
                        arc.cy = toBasicCoordY( static_cast<int32_t>( std::lround( cy ) ) );
                        arc.radius = radius;
                        arc.start_angle = 0.0;
                        arc.delta_angle = 360.0;

                        pour.points.emplace_back(
                                toBasicCoordX( static_cast<int32_t>( std::lround( cx + radius ) ) ),
                                toBasicCoordY( static_cast<int32_t>( std::lround( cy ) ) ), arc );
                    }
                    else
                    {
                        // Decode section-55 arc decoration for this piece.  Key by the
                        // start-corner ordinal: an arc from corner N to N+1 is stored on
                        // ARC_POINT N+1, matching the ASCII parser representation.
                        std::map<uint32_t, ARC> arcsByStart;

                        for( uint32_t a = 0; a < arcCount; ++a )
                        {
                            const size_t arcOff =
                                    sec55->physicalOffset
                                    + static_cast<size_t>( arcIndex + a ) * ARC_SIZE;

                            int32_t centerX = m_cursor.I32At( arcOff );
                            int32_t centerY = m_cursor.I32At( arcOff + 4 );
                            uint32_t startCorner = m_cursor.U32At( arcOff + 8 );
                            uint32_t packedAngles = m_cursor.U32At( arcOff + 12 );

                            if( startCorner >= cornerCount )
                                THROW_IO_ERROR( "Invalid PADS copper-pour arc corner index" );

                            int16_t beginTenths =
                                    static_cast<int16_t>( packedAngles & 0xFFFFU );
                            int16_t sweepTenths =
                                    static_cast<int16_t>( ( packedAngles >> 16 ) & 0xFFFFU );

                            if( isPour )
                            {
                                centerX += owner.rawX;
                                centerY += owner.rawY;
                            }

                            VECTOR2I start = rawPoint( startCorner );

                            ARC arc{};
                            arc.cx = toBasicCoordX( centerX );
                            arc.cy = toBasicCoordY( centerY );
                            arc.radius =
                                    std::hypot( static_cast<double>( start.x ) - centerX,
                                                static_cast<double>( start.y ) - centerY );
                            arc.start_angle = static_cast<double>( beginTenths ) / 10.0;
                            arc.delta_angle = static_cast<double>( sweepTenths ) / 10.0;

                            arcsByStart[startCorner] = arc;
                        }

                        for( uint32_t vertex = 0; vertex < cornerCount; ++vertex )
                        {
                            VECTOR2I p = rawPoint( vertex );

                            if( vertex > 0 )
                            {
                                auto arcIt = arcsByStart.find( vertex - 1 );

                                if( arcIt != arcsByStart.end() )
                                {
                                    pour.points.emplace_back( toBasicCoordX( p.x ),
                                                              toBasicCoordY( p.y ),
                                                              arcIt->second );
                                    continue;
                                }
                            }

                            pour.points.emplace_back( toBasicCoordX( p.x ),
                                                      toBasicCoordY( p.y ) );
                        }
                    }

                    vertexIndex += cornerCount;
                    arcIndex += arcCount;

                    m_pours.push_back( std::move( pour ) );
                }
            };

    for( uint32_t ownerIndex = 0; ownerIndex < owners.size(); ++ownerIndex )
        appendOwnerGeometry( ownerIndex );
}




/// Section 69 begins with 12 bytes of controller state followed by its logical layer records.
size_t BINARY_PARSER::layerStackupBase() const
{
    const SDB_SECTION* section = m_sdb.Section( 69 );

    if( !section || section->physicalCount == 0 )
        return 0;

    constexpr uint64_t CONTROLLER_LEAD_IN = 12;
    const uint64_t     base = static_cast<uint64_t>( section->physicalOffset ) + CONTROLLER_LEAD_IN;
    const uint64_t     bytes = static_cast<uint64_t>( section->physicalCount ) * section->stride;

    return base + bytes <= m_data.size() ? static_cast<size_t>( base ) : 0;
}

void BINARY_PARSER::parseLayerStackup()
{
    m_layerInfos.clear();

    const SDB_SECTION* section = getSection( SECTION::LayerTable );

    if( !section )
        THROW_IO_ERROR( "Missing PADS layer-stackup controller" );

    if( section->stride != 128 && section->stride != 136 && section->stride != 152 )
        THROW_IO_ERROR( "Invalid PADS layer-stackup stride" );

    static constexpr size_t NAME_LEN = 24;
    static constexpr size_t OFF_ROUT = 32;
    static constexpr size_t OFF_LAYTH = 52;
    static constexpr size_t OFF_COPTH = 56;
    static constexpr size_t OFF_DIEL = 60;

    auto layerFunction = []( int32_t aSerializedType )
    {
        switch( aSerializedType )
        {
        case 0: return PADS_LAYER_FUNCTION::UNASSIGNED;
        case 1: return PADS_LAYER_FUNCTION::ROUTING;
        case 2: return PADS_LAYER_FUNCTION::DRILL;
        case 3: return PADS_LAYER_FUNCTION::SILK_SCREEN;
        case 4: return PADS_LAYER_FUNCTION::PASTE_MASK;
        case 5: return PADS_LAYER_FUNCTION::SOLDER_MASK;
        case 6: return PADS_LAYER_FUNCTION::ASSEMBLY;
        default: return PADS_LAYER_FUNCTION::UNKNOWN;
        }
    };

    size_t recordBase = layerStackupBase();

    if( recordBase == 0 )
        THROW_IO_ERROR( "Missing PADS layer-stackup framing" );

    if( !m_cursor.InBounds( recordBase, static_cast<size_t>( section->physicalCount ) * section->stride ) )
        THROW_IO_ERROR( "Invalid PADS layer-stackup extent" );

    for( size_t k = 0; k < section->physicalCount; ++k )
    {
        size_t rec = recordBase + k * section->stride;

        SDB_RECORD layerRec = m_sdb.RecordAt( rec );
        LAYER_INFO info;
        info.number = static_cast<int>( k );
        info.name = layerRec.Str( 0, NAME_LEN );

        int32_t routingDir = layerRec.I32( OFF_ROUT );
        info.routing_direction = routingDir;

        info.layer_thickness = static_cast<double>( layerRec.I32( OFF_LAYTH ) );
        info.copper_thickness = static_cast<double>( layerRec.I32( OFF_COPTH ) );

        float dielectric = 0.0f;
        std::memcpy( &dielectric, &m_data[rec + OFF_DIEL], sizeof( float ) );
        info.dielectric_constant = static_cast<double>( dielectric );

        // The final word of record K-1 owns record K's LAYER_TYPE. The lag leaves the final
        // record's word as retained carrier state, like the other rotated flat controllers.
        const int32_t serializedType = k > 0 ? m_cursor.I32At( rec - 4 ) : 0;
        info.layer_type = k > 0 ? layerFunction( serializedType ) : PADS_LAYER_FUNCTION::UNASSIGNED;

        if( info.layer_type == PADS_LAYER_FUNCTION::UNKNOWN )
            THROW_IO_ERROR( "Invalid PADS serialized layer type" );

        info.is_copper = info.layer_type == PADS_LAYER_FUNCTION::ROUTING;
        info.required = info.is_copper;

        m_layerInfos.push_back( std::move( info ) );
    }
}


std::vector<LAYER_INFO> BINARY_PARSER::GetLayerInfos() const
{
    return m_layerInfos;
}


void BINARY_PARSER::linkPartsToDecals()
{
    if( m_parts.empty() || m_decals.empty() )
        return;

    if( usesDirectDecalChain() )
    {
        // Both old dialects resolve a placement's decal via the direct index in
        // m_partDecalIndex, against the decal-name table -- not through the parttype-index chain
        // below (v0x2022 does have a parttype-definition table, see parsePartTypeTable, but
        // placements don't reference it for their decal).
        if( m_partDecalIndex.empty() || m_decalNameTable.empty() )
            return;

        for( size_t partIdx = 0; partIdx < m_parts.size(); ++partIdx )
        {
            PART& part = m_parts[partIdx];

            if( !part.decal.empty() )
                continue;
            auto hintIt = m_partDecalIndex.find( partIdx );

            if( hintIt == m_partDecalIndex.end() )
                continue;
            uint32_t decalIndex = hintIt->second;

            if( decalIndex >= m_decalNameTable.size() )
                continue;
            const std::string& decalName = m_decalNameTable[decalIndex];

            if( !decalName.empty() && m_decals.count( decalName ) )
                part.decal = decalName;
        }

        return;
    }

    // Placement -> decal chain: parttype index I from m_partTypeIndex, then
    // m_partTypeDecalIndices[I] for the decal_index, then m_decalNameTable[decal_index] for the
    // name. The decal-name table covers connectors and mounting holes section 10 lacks, so this
    // resolves the full placed set.
    if( m_partTypeDecalIndices.empty() || m_decalNameTable.empty() )
        return;

    for( size_t partIdx = 0; partIdx < m_parts.size(); ++partIdx )
    {
        PART& part = m_parts[partIdx];

        if( !part.decal.empty() )
            continue;
        auto hintIt = m_partTypeIndex.find( partIdx );

        if( hintIt == m_partTypeIndex.end() )
            continue;
        uint32_t partTypeIdx = hintIt->second;

        if( partTypeIdx >= m_partTypeDecalIndices.size() )
            continue;
        const std::vector<int32_t>& decalIndices = m_partTypeDecalIndices[partTypeIdx];
        int32_t                     decalIndex = decalIndices.empty() ? -1 : decalIndices.front();

        // PADS binary direct-import test v2: modern placements serialize the selected
        // decal directly in the lagged placement record (+8).  This reproduces explicit
        // ASCII PARTTYPE@DECAL placements such as Y1, U3, J3 and D3.
        auto directDecalIt = m_partDecalIndex.find( partIdx );

        if( directDecalIt != m_partDecalIndex.end() && directDecalIt->second < m_decalNameTable.size() )
        {
            decalIndex = static_cast<int32_t>( directDecalIt->second );
        }
        else
        {
            uint8_t alternate = 0;
            auto    alternateIt = m_partDecalAlternate.find( partIdx );

            if( alternateIt != m_partDecalAlternate.end() )
                alternate = alternateIt->second;

            if( alternate < decalIndices.size() )
                decalIndex = decalIndices[alternate];
        }

        // An explicit placement overrides the parttype alternates
        auto placedIt = m_partDecalIndex.find( partIdx );

        if( placedIt != m_partDecalIndex.end() && placedIt->second < m_decalNameTable.size()
            && m_decals.count( m_decalNameTable[placedIt->second] ) )
        {
            decalIndex = static_cast<int32_t>( placedIt->second );
        }

        if( decalIndex < 0 || static_cast<size_t>( decalIndex ) >= m_decalNameTable.size() )
            continue;
        const std::string& decalName = m_decalNameTable[decalIndex];

        if( !decalName.empty() && m_decals.count( decalName ) )
            part.decal = decalName;

        // The *PARTTYPE alias (often a manufacturer part number) is more useful as the
        // footprint's BOM value than the physical decal name it resolves to -- e.g. a part
        // referencing PARTTYPE GRM15XR71C103KA86D that resolves to decal C-0402 should show
        // the part number, not "C-0402", as its value.
        if( part.value.empty() && partTypeIdx < m_partTypeNames.size() )
        {
            const std::string& typeName = m_partTypeNames[partTypeIdx];

            if( !typeName.empty() && typeName != part.decal )
                part.value = typeName;
        }
    }
}


} // namespace PADS_IO
