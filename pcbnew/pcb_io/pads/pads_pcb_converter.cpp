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

#include "pads_pcb_converter.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>

#include <fmt/format.h>

#include <wx/file.h>
#include <wx/filefn.h>
#include <wx/filename.h>
#include <wx/log.h>

#include <memory>
#include <embedded_files.h>
#include <font/font.h>
#include <paths.h>

#include <advanced_config.h>
#include <board.h>
#include <board_design_settings.h>
#include <footprint.h>
#include <pad.h>
#include <footprint.h>
#include <pad.h>
#include <footprint.h>
#include <pad.h>
#include <footprint.h>
#include <pad.h>
#include <footprint.h>
#include <pad.h>
#include <board_stackup_manager/board_stackup.h>
#include <geometry/eda_angle.h>
#include <geometry/shape_arc.h>
#include <geometry/shape_line_chain.h>
#include <io/pads/pads_common.h>
#include <math/util.h>
#include <netinfo.h>
#include <pcb_dimension.h>
#include <pcb_shape.h>
#include <pcb_text.h>
#include <pcb_track.h>
#include <reporter.h>
#include <string_utils.h>
#include <teardrop/teardrop.h>
#include <trigo.h>
#include <zone.h>


PADS_PCB_CONVERTER::PADS_PCB_CONVERTER( BOARD* aBoard, REPORTER* aReporter ) :
        m_board( aBoard ),
        m_reporter( aReporter )
{
}


void PADS_PCB_CONVERTER::SetSourceVersionComment( const wxString& aComment )
{
    if( !m_board || aComment.IsEmpty() )
        return;

    TITLE_BLOCK& titleBlock = m_board->GetTitleBlock();
    wxString current = titleBlock.GetComment( 0 );

    // COMMENT1 is shown by the standard KiCad page layout, so keep the source
    // version there. Preserve any pre-existing imported text rather than
    // silently replacing it.
    if( current.IsEmpty() )
    {
        titleBlock.SetComment( 0, aComment );
    }
    else if( current.Find( aComment ) == wxNOT_FOUND )
    {
        titleBlock.SetComment( 0, current + wxS( " | " ) + aComment );
    }
}


void PADS_PCB_CONVERTER::ConfigureTestPointPad( PAD* aPad ) const
{
    if( aPad )
        aPad->SetProperty( PAD_PROP::TESTPOINT );
}


void PADS_PCB_CONVERTER::ConfigureSyntheticTestPoint( FOOTPRINT* aFootprint, PAD* aPad,
                                                       int aPadDiameter,
                                                       PCB_LAYER_ID aCopperLayer ) const
{
    if( !aFootprint || !aPad )
        return;

    aFootprint->SetBoardOnly( true );
    aFootprint->Reference().SetVisible( false );
    aFootprint->Value().SetVisible( false );

    ConfigureTestPointPad( aPad );

    // Synthetic test points must remain physically accessible.  Add the
    // solder-mask opening on the same side as the copper pad.
    const PCB_LAYER_ID maskLayer =
            aCopperLayer == B_Cu ? B_Mask : F_Mask;

    aPad->SetLayerSet( aPad->GetLayerSet().set( maskLayer ) );

    constexpr int SILK_STROKE_NM = 100000;
    constexpr int SILK_RADIAL_MARGIN_NM = 300000;

    PCB_LAYER_ID silkLayer =
            aCopperLayer == B_Cu ? B_SilkS : F_SilkS;

    VECTOR2I center = aPad->GetPosition();

    int radius = std::max(
            aPadDiameter / 2 + SILK_RADIAL_MARGIN_NM,
            SILK_STROKE_NM );

    PCB_SHAPE* circle = new PCB_SHAPE( aFootprint );
    circle->SetShape( SHAPE_T::CIRCLE );
    circle->SetLayer( silkLayer );
    circle->SetCenter( center );
    circle->SetEnd( VECTOR2I( center.x + radius, center.y ) );
    circle->SetStroke(
            STROKE_PARAMS( SILK_STROKE_NM, LINE_STYLE::SOLID ) );

    aFootprint->Add( circle );

    // Show the maximum free-text capture radius used by
    // FindNearbyTestPointText() on User.1, outside production silkscreen.
    constexpr int TP_CAPTURE_RADIUS_NM = 2500000;
    constexpr int TP_CAPTURE_STROKE_NM = 50000;

    PCB_SHAPE* captureCircle = new PCB_SHAPE( aFootprint );
    captureCircle->SetShape( SHAPE_T::CIRCLE );
    captureCircle->SetLayer( User_1 );
    captureCircle->SetCenter( center );
    captureCircle->SetEnd(
            VECTOR2I( center.x + TP_CAPTURE_RADIUS_NM, center.y ) );
    captureCircle->SetStroke(
            STROKE_PARAMS( TP_CAPTURE_STROKE_NM, LINE_STYLE::SOLID ) );

    aFootprint->Add( captureCircle );
}


namespace
{
uint16_t padsFontU16( const std::vector<unsigned char>& aData, size_t aOffset )
{
    return static_cast<uint16_t>( aData[aOffset] )
           | static_cast<uint16_t>( aData[aOffset + 1] << 8 );
}


void appendU16( std::vector<char>& aOut, uint16_t aValue )
{
    aOut.push_back( static_cast<char>( aValue & 0xFF ) );
    aOut.push_back( static_cast<char>( ( aValue >> 8 ) & 0xFF ) );
}


void appendI16( std::vector<char>& aOut, int16_t aValue )
{
    appendU16( aOut, static_cast<uint16_t>( aValue ) );
}


bool validatePadsRomansim( const std::vector<unsigned char>& aData )
{
    static constexpr size_t TABLE_OFFSET = 0x1C;
    static constexpr size_t GLYPH_COUNT = 224; // U+0020..U+00FF
    static constexpr size_t SENTINEL_OFFSET = TABLE_OFFSET + GLYPH_COUNT * 4;
    static constexpr size_t GEOMETRY_OFFSET = SENTINEL_OFFSET + 4;

    if( aData.size() < GEOMETRY_OFFSET )
        return false;

    if( padsFontU16( aData, 0x00 ) != 0x2267 || padsFontU16( aData, 0x02 ) != 0x0101
        || padsFontU16( aData, 0x08 ) != 32 || padsFontU16( aData, 0x0C ) != 7
        || padsFontU16( aData, 0x14 ) != 32 || padsFontU16( aData, 0x16 ) != 255
        || padsFontU16( aData, SENTINEL_OFFSET + 2 ) != 0xFFFF )
    {
        return false;
    }

    const uint16_t geometrySize = padsFontU16( aData, SENTINEL_OFFSET );

    if( GEOMETRY_OFFSET + geometrySize != aData.size() )
        return false;

    uint16_t previous = 0;

    for( size_t i = 0; i < GLYPH_COUNT; ++i )
    {
        uint16_t start = padsFontU16( aData, TABLE_OFFSET + i * 4 );
        uint16_t end = ( i + 1 < GLYPH_COUNT )
                               ? padsFontU16( aData, TABLE_OFFSET + ( i + 1 ) * 4 )
                               : geometrySize;

        if( start < previous || end < start || end > geometrySize || ( end - start ) % 2 )
            return false;

        if( end - start < 2 )
            return false;

        size_t pos = GEOMETRY_OFFSET + start;
        size_t limit = GEOMETRY_OFFSET + end;
        bool terminated = false;

        while( pos + 1 < limit )
        {
            unsigned char x = aData[pos++];
            unsigned char y = aData[pos++];

            if( x == 0xFF )
            {
                if( y == 0xFF )
                {
                    terminated = true;
                    break;
                }

                if( y != 0xFE )
                    return false;
            }
            else if( x > 0x7F || y > 0x7F )
            {
                return false;
            }
        }

        if( !terminated )
            return false;

        previous = start;
    }

    return true;
}


bool convertPadsRomansim( const std::vector<unsigned char>& aData, std::vector<char>& aOut )
{
    if( !validatePadsRomansim( aData ) )
        return false;

    static constexpr size_t TABLE_OFFSET = 0x1C;
    static constexpr size_t GLYPH_COUNT = 224;
    static constexpr size_t SENTINEL_OFFSET = TABLE_OFFSET + GLYPH_COUNT * 4;
    static constexpr size_t GEOMETRY_OFFSET = SENTINEL_OFFSET + 4;
    static constexpr int BASELINE = 7;
    static constexpr int X_UNITS = 34;
    static constexpr int Y_UNITS = 32;
    static constexpr char FONT_NAME[] = "PADS Romansim";

    aOut.clear();
    aOut.insert( aOut.end(), { 'K', 'I', 'C', 'A', 'D', 'S', 'F', '1' } );
    appendU16( aOut, sizeof( FONT_NAME ) - 1 );
    appendU16( aOut, 32 );
    appendU16( aOut, GLYPH_COUNT );
    appendU16( aOut, X_UNITS );
    appendU16( aOut, Y_UNITS );
    aOut.insert( aOut.end(), FONT_NAME, FONT_NAME + sizeof( FONT_NAME ) - 1 );

    const uint16_t geometrySize = padsFontU16( aData, SENTINEL_OFFSET );

    for( size_t i = 0; i < GLYPH_COUNT; ++i )
    {
        uint16_t start = padsFontU16( aData, TABLE_OFFSET + i * 4 );
        uint16_t advance = padsFontU16( aData, TABLE_OFFSET + i * 4 + 2 );
        uint16_t end = ( i + 1 < GLYPH_COUNT )
                               ? padsFontU16( aData, TABLE_OFFSET + ( i + 1 ) * 4 )
                               : geometrySize;

        std::vector<std::vector<std::pair<int16_t, int16_t>>> strokes;
        std::vector<std::pair<int16_t, int16_t>> current;
        size_t pos = GEOMETRY_OFFSET + start;
        size_t limit = GEOMETRY_OFFSET + end;

        while( pos + 1 < limit )
        {
            unsigned char x = aData[pos++];
            unsigned char y = aData[pos++];

            if( x == 0xFF && y == 0xFF )
            {
                if( !current.empty() )
                    strokes.push_back( std::move( current ) );
                break;
            }

            if( x == 0xFF && y == 0xFE )
            {
                if( !current.empty() )
                {
                    strokes.push_back( std::move( current ) );
                    current.clear();
                }
                continue;
            }

            current.emplace_back( static_cast<int16_t>( x ),
                                  static_cast<int16_t>( BASELINE - static_cast<int>( y ) ) );
        }

        appendU16( aOut, advance );
        appendU16( aOut, static_cast<uint16_t>( strokes.size() ) );

        for( const auto& stroke : strokes )
        {
            appendU16( aOut, static_cast<uint16_t>( stroke.size() ) );

            for( const auto& point : stroke )
            {
                appendI16( aOut, point.first );
                appendI16( aOut, point.second );
            }
        }
    }

    return true;
}
}


void PADS_PCB_CONVERTER::PreparePadsRomansimFont()
{
    if( !m_board )
        return;

    wxFileName fontPath;
    fontPath.AssignDir( PATHS::GetStockDataPath() );
    fontPath.AppendDir( wxS( "resources" ) );
    fontPath.AppendDir( wxS( "pads" ) );
    fontPath.SetFullName( wxS( "romansim.fnt" ) );

    if( !fontPath.FileExists() )
        return; // Deliberately silent: the established v2.9 path remains the fallback.

    wxFile file( fontPath.GetFullPath() );

    if( !file.IsOpened() )
        return;

    wxFileOffset length = file.Length();

    if( length <= 0 || length > 1024 * 1024 )
        return;

    std::vector<unsigned char> source( static_cast<size_t>( length ) );

    const auto bytesRead = file.Read( source.data(), source.size() );

    if( bytesRead != static_cast<decltype( bytesRead )>( source.size() ) )
        return;

    std::vector<char> converted;

    if( !convertPadsRomansim( source, converted ) )
    {
        if( m_reporter )
            m_reporter->Report( _( "romansim.fnt was found but is not a recognized PADS Romansim stroke font; using the standard PADS text fallback." ),
                                RPT_SEVERITY_WARNING );
        return;
    }

    auto embedded = std::make_shared<EMBEDDED_FILES::EMBEDDED_FILE>();
    embedded->name = wxS( "alternate.kicad_stroke_font" );
    embedded->type = EMBEDDED_FILES::EMBEDDED_FILE::FILE_TYPE::FONT;
    embedded->decompressedData = std::move( converted );

    if( EMBEDDED_FILES::CompressAndEncode( *embedded ) != EMBEDDED_FILES::RETURN_CODE::OK )
        return;

    m_board->GetEmbeddedFiles()->AddFile( embedded );
    m_board->GetEmbeddedFiles()->SetAreFontsEmbedded( true );
    const std::vector<wxString>* embeddedFonts = m_board->GetEmbeddedFiles()->UpdateFontFiles();

    KIFONT::FONT* font = KIFONT::FONT::GetFont( wxEmptyString, false, false, embeddedFonts );
    KIFONT::FONT* builtin = KIFONT::FONT::GetFont();

    if( font && font->IsStroke() && font != builtin )
    {
        m_padsRomansimFont = font;

        if( m_reporter )
            m_reporter->Report( _( "Using PADS Romansim as the embedded alternate stroke font." ), RPT_SEVERITY_INFO );
    }
    else
    {
        m_board->GetEmbeddedFiles()->RemoveFile( embedded->name );
    }
}


VECTOR2I PADS_PCB_CONVERTER::GetPadsRomansimAnchorCorrection( const wxString& aVJust,
                                                               int aTextSize,
                                                               int aStrokeWidth,
                                                               bool aMirrored ) const
{
    // PADS Romansim v3.6 anchor metric correction.
    //
    // Keep the v3.5.2 vertical model unchanged; controlled binary tests showed that
    // it gives the expected UP/CENTER/DOWN displacement.  v3.6 adds the independent
    // horizontal metric visible in PADS' serialized rendered bounding boxes: the
    // selected LEFT/CENTER/RIGHT anchor lies half a stroke to the right of the
    // corresponding rendered bbox edge/centre.  Mirroring reverses local X.
    const double stroke = static_cast<double>( aStrokeWidth );
    const double horizontalShift = ( aMirrored ? 0.5 : -0.5 ) * stroke;

    double verticalShift = 0.0;

    if( aVJust == wxS( "UP" ) )
        verticalShift = -( 7.0 / 32.0 ) * aTextSize + 0.052 * stroke;
    else if( aVJust == wxS( "DOWN" ) )
        verticalShift = 0.17 * aTextSize + 0.052 * stroke;
    else
        verticalShift = ( 12.5 / 32.0 - 0.415 ) * aTextSize + 0.052 * stroke;

    return VECTOR2I( KiROUND( horizontalShift ), KiROUND( verticalShift ) );
}


void PADS_PCB_CONVERTER::SetOrigin( double aX, double aY )
{
    m_originX = aX;
    m_originY = aY;
}


bool PADS_PCB_CONVERTER::SetOriginFromOutlines( const std::vector<PADS_IO::POLYLINE>& aOutlines )
{
    if( aOutlines.empty() )
        return false;

    double minX = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();
    double minY = std::numeric_limits<double>::max();
    double maxY = std::numeric_limits<double>::lowest();

    for( const PADS_IO::POLYLINE& outline : aOutlines )
    {
        for( const PADS_IO::ARC_POINT& pt : outline.points )
        {
            minX = std::min( minX, pt.x );
            maxX = std::max( maxX, pt.x );
            minY = std::min( minY, pt.y );
            maxY = std::max( maxY, pt.y );
        }
    }

    if( minX >= maxX || minY >= maxY )
        return false;

    m_originX = ( minX + maxX ) / 2.0;
    m_originY = ( minY + maxY ) / 2.0;

    return true;
}


int PADS_PCB_CONVERTER::ScaleSize( double aVal ) const
{
    int64_t nm = m_unitConverter.ToNanometersSize( aVal );

    return static_cast<int>( std::clamp<int64_t>( nm, INT_MIN, INT_MAX ) );
}


int PADS_PCB_CONVERTER::ScaleCoord( double aVal, bool aIsX ) const
{
    return PADS_COMMON::PadsScaleCoord( aVal, aIsX, m_originX, m_originY, m_scaleFactor );
}


VECTOR2I PADS_PCB_CONVERTER::ScalePoint( double aX, double aY ) const
{
    return VECTOR2I( ScaleCoord( aX, true ), ScaleCoord( aY, false ) );
}


void PADS_PCB_CONVERTER::SetupLayers( const std::vector<PADS_IO::LAYER_INFO>& aPadsLayers, int aPadsLayerCount,
                                      const LAYER_MAPPING_HANDLER& aMappingHandler, bool aResolveUnknownTypeByName )
{
    m_layerMapper.SetCopperLayerCount( aPadsLayerCount );

    auto convertLayerType =
            []( PADS_IO::PADS_LAYER_FUNCTION func ) -> PADS_LAYER_TYPE
            {
                switch( func )
                {
                case PADS_IO::PADS_LAYER_FUNCTION::ROUTING:
                case PADS_IO::PADS_LAYER_FUNCTION::PLANE:
                case PADS_IO::PADS_LAYER_FUNCTION::MIXED:
                    return PADS_LAYER_TYPE::COPPER_INNER;
                case PADS_IO::PADS_LAYER_FUNCTION::SOLDER_MASK:
                    return PADS_LAYER_TYPE::SOLDERMASK_TOP;
                case PADS_IO::PADS_LAYER_FUNCTION::PASTE_MASK:
                    return PADS_LAYER_TYPE::PASTE_TOP;
                case PADS_IO::PADS_LAYER_FUNCTION::SILK_SCREEN:
                    return PADS_LAYER_TYPE::SILKSCREEN_TOP;
                case PADS_IO::PADS_LAYER_FUNCTION::ASSEMBLY:
                    return PADS_LAYER_TYPE::ASSEMBLY_TOP;
                case PADS_IO::PADS_LAYER_FUNCTION::DOCUMENTATION:
                    return PADS_LAYER_TYPE::DOCUMENTATION;
                case PADS_IO::PADS_LAYER_FUNCTION::DRILL:
                    return PADS_LAYER_TYPE::DRILL_DRAWING;
                default:
                    return PADS_LAYER_TYPE::UNKNOWN;
                }
            };

    for( const PADS_IO::LAYER_INFO& padsInfo : aPadsLayers )
    {
        PADS_LAYER_INFO info;
        info.padsLayerNum = padsInfo.number;
        info.name = padsInfo.name;

        if( padsInfo.layer_type != PADS_IO::PADS_LAYER_FUNCTION::UNKNOWN
            && padsInfo.layer_type != PADS_IO::PADS_LAYER_FUNCTION::UNASSIGNED )
        {
            info.type = convertLayerType( padsInfo.layer_type );

            std::string lowerName = padsInfo.name;
            std::transform( lowerName.begin(), lowerName.end(), lowerName.begin(),
                            []( unsigned char c )
                            {
                                return std::tolower( c );
                            } );

            bool isBottom = lowerName.find( "bottom" ) != std::string::npos
                            || lowerName.find( "bot" ) != std::string::npos;

            if( info.type == PADS_LAYER_TYPE::SOLDERMASK_TOP && isBottom )
                info.type = PADS_LAYER_TYPE::SOLDERMASK_BOTTOM;
            else if( info.type == PADS_LAYER_TYPE::PASTE_TOP && isBottom )
                info.type = PADS_LAYER_TYPE::PASTE_BOTTOM;
            else if( info.type == PADS_LAYER_TYPE::SILKSCREEN_TOP && isBottom )
                info.type = PADS_LAYER_TYPE::SILKSCREEN_BOTTOM;
            else if( info.type == PADS_LAYER_TYPE::ASSEMBLY_TOP && isBottom )
                info.type = PADS_LAYER_TYPE::ASSEMBLY_BOTTOM;
            else if( info.type == PADS_LAYER_TYPE::COPPER_INNER )
            {
                if( padsInfo.number == 1 )
                    info.type = PADS_LAYER_TYPE::COPPER_TOP;
                else if( padsInfo.number == aPadsLayerCount )
                    info.type = PADS_LAYER_TYPE::COPPER_BOTTOM;
            }
        }
        else
        {
            info.type = m_layerMapper.GetLayerType( padsInfo.number );

            if( aResolveUnknownTypeByName && info.type == PADS_LAYER_TYPE::UNKNOWN )
            {
                info.type = m_layerMapper.ParseLayerName( padsInfo.name );

                if( info.type == PADS_LAYER_TYPE::UNKNOWN )
                    info.type = PADS_LAYER_TYPE::DOCUMENTATION;
            }
        }

        info.required = padsInfo.required;
        m_layerInfos.push_back( info );
    }

    std::vector<INPUT_LAYER_DESC> inputDescs = m_layerMapper.BuildInputLayerDescriptions( m_layerInfos );

    if( aMappingHandler )
        m_layerMap = aMappingHandler( inputDescs );

    // SetCopperLayerCount past MAX_CU_LAYERS enables layer ids beyond PCB_LAYER_ID, and BASE_SET
    // resizes rather than rejecting. KiCad also requires an even count, and a one-layer PADS board
    // is real, so round up before capping.
    int requested = std::max( aPadsLayerCount, 2 );

    if( requested % 2 )
        requested++;

    m_copperLayerCount = std::min( requested, MAX_CU_LAYERS );

    if( aPadsLayerCount > MAX_CU_LAYERS && m_reporter )
    {
        // mapInnerCopperLayer collapses everything past the cap onto the last inner layer rather
        // than discarding it, so say that rather than claiming the layers were dropped
        m_reporter->Report( wxString::Format( _( "The PADS file declares %d copper layers; KiCad supports "
                                                 "%d, so the layers past that share the last inner layer." ),
                                              aPadsLayerCount, MAX_CU_LAYERS ),
                            RPT_SEVERITY_WARNING );
    }

    m_board->SetCopperLayerCount( m_copperLayerCount );
}


PCB_LAYER_ID PADS_PCB_CONVERTER::GetMappedLayer( int aPadsLayer ) const
{
    for( const PADS_LAYER_INFO& info : m_layerInfos )
    {
        if( info.padsLayerNum == aPadsLayer )
        {
            auto it = m_layerMap.find( PADS_COMMON::ConvertText( info.name ) );

            if( it != m_layerMap.end() && it->second != UNDEFINED_LAYER )
                return it->second;

            return m_layerMapper.GetAutoMapLayer( aPadsLayer, info.type );
        }
    }

    return m_layerMapper.GetAutoMapLayer( aPadsLayer );
}


void PADS_PCB_CONVERTER::BuildStackup( const std::vector<PADS_IO::LAYER_INFO>& aPadsLayers )
{
    std::vector<const PADS_IO::LAYER_INFO*> copperLayerInfos;

    for( const PADS_IO::LAYER_INFO& li : aPadsLayers )
    {
        if( li.is_copper )
            copperLayerInfos.push_back( &li );
    }

    bool hasStackupData = false;

    for( const PADS_IO::LAYER_INFO* li : copperLayerInfos )
    {
        if( li->layer_thickness > 0.0 || li->dielectric_constant > 0.0 )
        {
            hasStackupData = true;
            break;
        }
    }

    if( !hasStackupData )
        return;

    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    BOARD_STACKUP&         stackup = bds.GetStackupDescriptor();

    stackup.RemoveAll();
    stackup.BuildDefaultStackupList( &bds, m_copperLayerCount );

    std::map<PCB_LAYER_ID, const PADS_IO::LAYER_INFO*> copperInfoMap;

    for( const PADS_IO::LAYER_INFO* li : copperLayerInfos )
    {
        PCB_LAYER_ID kicadLayer = GetMappedLayer( li->number );

        if( kicadLayer != UNDEFINED_LAYER )
            copperInfoMap[kicadLayer] = li;
    }

    // A dielectric item carries the thickness and permittivity of the copper layer above it.
    const PADS_IO::LAYER_INFO* prevCopperInfo = nullptr;

    for( BOARD_STACKUP_ITEM* item : stackup.GetList() )
    {
        if( item->GetType() == BOARD_STACKUP_ITEM_TYPE::BS_ITEM_TYPE_COPPER )
        {
            auto it = copperInfoMap.find( item->GetBrdLayerId() );

            if( it != copperInfoMap.end() )
            {
                prevCopperInfo = it->second;

                if( it->second->copper_thickness > 0.0 )
                    item->SetThickness( ScaleSize( it->second->copper_thickness ) );
            }
        }
        else if( item->GetType() == BOARD_STACKUP_ITEM_TYPE::BS_ITEM_TYPE_DIELECTRIC )
        {
            if( prevCopperInfo )
            {
                if( prevCopperInfo->layer_thickness > 0.0 )
                    item->SetThickness( ScaleSize( prevCopperInfo->layer_thickness ) );

                if( prevCopperInfo->dielectric_constant > 0.0 )
                    item->SetEpsilonR( prevCopperInfo->dielectric_constant );
            }
        }
        else if( item->GetType() == BOARD_STACKUP_ITEM_TYPE::BS_ITEM_TYPE_SILKSCREEN )
        {
            item->SetColor( wxT( "White" ) );
        }
        else if( item->GetType() == BOARD_STACKUP_ITEM_TYPE::BS_ITEM_TYPE_SOLDERMASK )
        {
            item->SetColor( wxT( "Green" ) );
        }
    }

    bds.SetBoardThickness( stackup.BuildBoardThicknessFromStackup() );
    bds.m_HasStackup = true;
}



std::optional<size_t> PADS_PCB_CONVERTER::FindNearbyTestPointText(
        const std::vector<PADS_IO::TEXT>& aTexts, const std::set<wxString>& aComponentRefs,
        const std::set<size_t>& aConsumed, const VECTOR2I& aPosition,
        PCB_LAYER_ID aSilkLayer ) const
{
    constexpr double STRONG_RADIUS_NM = 3000000.0;
    constexpr double MAX_RADIUS_NM = 2500000.0;
    constexpr double AMBIGUITY_GAP_NM = 1500000.0;

    std::optional<size_t> bestIndex;
    double bestDistance = std::numeric_limits<double>::max();
    double secondDistance = std::numeric_limits<double>::max();

    for( size_t i = 0; i < aTexts.size(); ++i )
    {
        if( aConsumed.count( i ) )
            continue;

        const PADS_IO::TEXT& padsText = aTexts[i];

        if( GetMappedLayer( padsText.layer ) != aSilkLayer )
            continue;

        wxString label = PADS_COMMON::ConvertText( padsText.content );
        label.Trim( true );
        label.Trim( false );

        if( label.empty() )
            continue;

        bool isComponentRef = false;

        for( const wxString& ref : aComponentRefs )
        {
            if( label.CmpNoCase( ref ) == 0 )
            {
                isComponentRef = true;
                break;
            }
        }

        if( isComponentRef )
            continue;

        PCB_TEXT probe( m_board );
        probe.SetText( PADS_COMMON::ConvertText( padsText.content ) );

        int scaledSize = ScaleSize( padsText.height );

        if( m_padsRomansimFont )
        {
            probe.SetTextSize( VECTOR2I( scaledSize, scaledSize ) );
        }
        else
        {
            int charHeight = static_cast<int>(
                    scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextHeightScale );
            int charWidth = static_cast<int>(
                    scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextWidthScale );
            probe.SetTextSize( VECTOR2I( charWidth, charHeight ) );
        }

        if( padsText.width > 0 )
            probe.SetTextThickness( ScaleSize( padsText.width ) );

        EDA_ANGLE textAngle( padsText.rotation, DEGREES_T );
        probe.SetTextAngle( textAngle );
        probe.SetPosition( ScalePoint( padsText.location.x, padsText.location.y ) );

        if( m_padsRomansimFont )
        {
            VECTOR2I metricShift = GetPadsRomansimAnchorCorrection(
                    PADS_COMMON::ConvertText( padsText.vjust ), scaledSize,
                    probe.GetTextThickness(), padsText.mirrored );
            RotatePoint( metricShift, textAngle );
            probe.SetPosition( probe.GetPosition() + metricShift );
        }

        if( padsText.hjust == "LEFT" )
            probe.SetHorizJustify( GR_TEXT_H_ALIGN_LEFT );
        else if( padsText.hjust == "RIGHT" )
            probe.SetHorizJustify( GR_TEXT_H_ALIGN_RIGHT );
        else
            probe.SetHorizJustify( GR_TEXT_H_ALIGN_CENTER );

        if( padsText.vjust == "UP" )
            probe.SetVertJustify( GR_TEXT_V_ALIGN_TOP );
        else if( padsText.vjust == "DOWN" )
            probe.SetVertJustify( GR_TEXT_V_ALIGN_BOTTOM );
        else
            probe.SetVertJustify( GR_TEXT_V_ALIGN_CENTER );

        probe.SetKeepUpright( false );
        probe.SetLayer( aSilkLayer );
        probe.SetMirrored( padsText.mirrored );

        const BOX2I textBox = probe.GetBoundingBox();
        const int nearestX = std::clamp( aPosition.x, textBox.GetLeft(), textBox.GetRight() );
        const int nearestY = std::clamp( aPosition.y, textBox.GetTop(), textBox.GetBottom() );
        const double dx = static_cast<double>( nearestX ) - aPosition.x;
        const double dy = static_cast<double>( nearestY ) - aPosition.y;
        const double distance = std::hypot( dx, dy );

        if( distance > MAX_RADIUS_NM )
            continue;

        if( distance < bestDistance )
        {
            secondDistance = bestDistance;
            bestDistance = distance;
            bestIndex = i;
        }
        else if( distance < secondDistance )
        {
            secondDistance = distance;
        }
    }

    if( !bestIndex )
        return std::nullopt;

    if( bestDistance <= STRONG_RADIUS_NM )
        return bestIndex;

    if( secondDistance < std::numeric_limits<double>::max()
        && secondDistance <= bestDistance + AMBIGUITY_GAP_NM
        && secondDistance <= bestDistance * 1.5 )
    {
        return std::nullopt;
    }

    return bestIndex;
}


void PADS_PCB_CONVERTER::AddAttachedTestPointText( FOOTPRINT* aFootprint,
                                                    const PADS_IO::TEXT& padsText ) const
{
    if( !aFootprint )
        return;

    PCB_TEXT* text = new PCB_TEXT( aFootprint );
    text->SetText( PADS_COMMON::ConvertText( padsText.content ) );

    int scaledSize = ScaleSize( padsText.height );

    if( m_padsRomansimFont )
        text->SetTextSize( VECTOR2I( scaledSize, scaledSize ) );
    else
    {
        int charHeight = static_cast<int>(
                scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextHeightScale );
        int charWidth = static_cast<int>(
                scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextWidthScale );
        text->SetTextSize( VECTOR2I( charWidth, charHeight ) );
    }

    if( padsText.width > 0 )
        text->SetTextThickness( ScaleSize( padsText.width ) );

    EDA_ANGLE textAngle( padsText.rotation, DEGREES_T );
    text->SetTextAngle( textAngle );
    text->SetPosition( ScalePoint( padsText.location.x, padsText.location.y ) );

    if( m_padsRomansimFont )
    {
        VECTOR2I metricShift = GetPadsRomansimAnchorCorrection(
                PADS_COMMON::ConvertText( padsText.vjust ), scaledSize,
                text->GetTextThickness(), padsText.mirrored );
        RotatePoint( metricShift, textAngle );
        text->SetPosition( text->GetPosition() + metricShift );
    }

    if( padsText.hjust == "LEFT" )
        text->SetHorizJustify( GR_TEXT_H_ALIGN_LEFT );
    else if( padsText.hjust == "RIGHT" )
        text->SetHorizJustify( GR_TEXT_H_ALIGN_RIGHT );
    else
        text->SetHorizJustify( GR_TEXT_H_ALIGN_CENTER );

    if( padsText.vjust == "UP" )
        text->SetVertJustify( GR_TEXT_V_ALIGN_TOP );
    else if( padsText.vjust == "DOWN" )
        text->SetVertJustify( GR_TEXT_V_ALIGN_BOTTOM );
    else
        text->SetVertJustify( GR_TEXT_V_ALIGN_CENTER );

    PCB_LAYER_ID textLayer = GetMappedLayer( padsText.layer );

    if( textLayer == UNDEFINED_LAYER )
        textLayer = aFootprint->GetLayer() == B_Cu ? B_SilkS : F_SilkS;

    text->SetLayer( textLayer );
    text->SetKeepUpright( false );
    text->SetMirrored( padsText.mirrored );
    aFootprint->Add( text );
}



void PADS_PCB_CONVERTER::EnsureNet( const std::string& aNetName )
{
    if( aNetName.empty() )
        return;

    wxString wxName = PADS_COMMON::ConvertInvertedNetName( aNetName );

    if( m_board->FindNet( wxName ) == nullptr )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( m_board, wxName, static_cast<int>( m_board->GetNetCount() ) + 1 );
        m_board->Add( net );
    }
}


void PADS_PCB_CONVERTER::AppendArcPoints( SHAPE_LINE_CHAIN& aChain, const std::vector<PADS_IO::ARC_POINT>& aPts ) const
{
    if( aPts.empty() )
        return;

    // Single full-circle entry becomes a 36-segment polygon
    if( aPts.size() == 1 && aPts[0].is_arc && std::abs( aPts[0].arc.delta_angle ) >= 359.0 )
    {
        VECTOR2I center = ScalePoint( aPts[0].arc.cx, aPts[0].arc.cy );
        int      radius = ScaleSize( aPts[0].arc.radius );

        constexpr int NUM_SEGS = 36;

        for( int i = 0; i < NUM_SEGS; i++ )
        {
            double angle = 2.0 * M_PI * i / NUM_SEGS;
            aChain.Append( center.x + KiROUND( radius * cos( angle ) ),
                           center.y + KiROUND( radius * sin( angle ) ) );
        }

        return;
    }

    aChain.Append( ScalePoint( aPts[0].x, aPts[0].y ) );

    for( size_t i = 1; i < aPts.size(); i++ )
    {
        const PADS_IO::ARC_POINT& pt = aPts[i];

        if( pt.is_arc )
        {
            SHAPE_ARC              arc = MakeMidpointArc( aPts[i - 1], pt, 0 );
            const SHAPE_LINE_CHAIN arcPoly = arc.ConvertToPolyline();

            for( int j = 1; j < arcPoly.PointCount(); j++ )
                aChain.Append( arcPoly.CPoint( j ).x, arcPoly.CPoint( j ).y );
        }
        else
        {
            aChain.Append( ScalePoint( pt.x, pt.y ) );
        }
    }
}


SHAPE_ARC PADS_PCB_CONVERTER::MakeMidpointArc( const PADS_IO::ARC_POINT& aPrev, const PADS_IO::ARC_POINT& aCurr,
                                               int aWidth ) const
{
    VECTOR2I start = ScalePoint( aPrev.x, aPrev.y );
    VECTOR2I end = ScalePoint( aCurr.x, aCurr.y );

    double midX, midY;

    if( aCurr.arc.radius == 0.0 )
    {
        // Route arcs specify only CW/CCW direction without explicit geometry.
        // They are semicircles between the two endpoints. Compute the midpoint
        // on the perpendicular bisector of the chord, at distance radius from
        // the chord center (where radius = half the chord length).
        double dx = aCurr.x - aPrev.x;
        double dy = aCurr.y - aPrev.y;

        if( aCurr.arc.delta_angle < 0 )
        {
            // CW: arc bulges to the left of the start-to-end direction
            midX = ( aPrev.x + aCurr.x ) / 2.0 - dy / 2.0;
            midY = ( aPrev.y + aCurr.y ) / 2.0 + dx / 2.0;
        }
        else
        {
            // CCW: arc bulges to the right of the start-to-end direction
            midX = ( aPrev.x + aCurr.x ) / 2.0 + dy / 2.0;
            midY = ( aPrev.y + aCurr.y ) / 2.0 - dx / 2.0;
        }
    }
    else
    {
        // Full arc with explicit center and radius (pours, decals, board outlines).
        // Compute the arc midpoint in PADS coordinate space (before the Y-axis
        // flip in ScaleCoord) so the 3-point constructor gets the correct winding.
        double startAngleRad = atan2( aPrev.y - aCurr.arc.cy, aPrev.x - aCurr.arc.cx );
        double midAngleRad = startAngleRad + ( aCurr.arc.delta_angle * M_PI / 180.0 ) / 2.0;

        midX = aCurr.arc.cx + aCurr.arc.radius * cos( midAngleRad );
        midY = aCurr.arc.cy + aCurr.arc.radius * sin( midAngleRad );
    }

    return SHAPE_ARC( start, ScalePoint( midX, midY ), end, aWidth );
}


size_t PADS_PCB_CONVERTER::LoadTracks(
        const std::vector<PADS_IO::ROUTE>& aRoutes,
        bool aAllowUnconnected, int aMinimumWidth )
{
    constexpr int MIN_ROUTE_LENGTH_NM = 1000;

    using STRAIGHT_ROUTE_KEY =
            std::tuple<int, int, int, int, int, int, int>;
    using ARC_ROUTE_KEY =
            std::tuple<int, int, int, int, int, int, int, int, int, long long>;

    std::set<STRAIGHT_ROUTE_KEY> emittedStraightRoutes;
    std::set<ARC_ROUTE_KEY>      emittedArcRoutes;
    size_t                       duplicatePhysicalRoutes = 0;

    for( const PADS_IO::ROUTE& route : aRoutes )
    {
        NETINFO_ITEM* net = nullptr;

        if( !route.net_name.empty() )
        {
            net = m_board->FindNet( PADS_COMMON::ConvertInvertedNetName( route.net_name ) );

            if( !net )
                continue;
        }
        else if( !aAllowUnconnected )
        {
            continue;
        }

        const int netCode = net ? net->GetNetCode() : 0;

        for( const PADS_IO::TRACK& trackDef : route.tracks )
        {
            if( trackDef.points.size() < 2 )
                continue;

            PCB_LAYER_ID trackLayer = GetMappedLayer( trackDef.layer );

            if( !IsCopperLayer( trackLayer ) )
            {
                if( m_reporter )
                {
                    m_reporter->Report(
                            wxString::Format(
                                    _( "Skipped a route on non-copper or unmapped PADS layer %d." ),
                                    trackDef.layer ),
                            RPT_SEVERITY_WARNING );
                }

                continue;
            }

            int trackWidth = ScaleSize( trackDef.width );

            if( aMinimumWidth > 0 )
                trackWidth = std::max( trackWidth, aMinimumWidth );
            else if( trackWidth <= 0 )
            {
                if( m_reporter )
                {
                    m_reporter->Report(
                            wxString::Format(
                                    _( "Skipped a non-positive-width route on PADS layer %d." ),
                                    trackDef.layer ),
                            RPT_SEVERITY_WARNING );
                }

                continue;
            }

            for( size_t i = 0; i + 1 < trackDef.points.size(); ++i )
            {
                const PADS_IO::ARC_POINT& p1 = trackDef.points[i];
                const PADS_IO::ARC_POINT& p2 = trackDef.points[i + 1];

                VECTOR2I start = ScalePoint( p1.x, p1.y );
                VECTOR2I end = ScalePoint( p2.x, p2.y );

                const int64_t dx = static_cast<int64_t>( end.x ) - start.x;
                const int64_t dy = static_cast<int64_t>( end.y ) - start.y;

                if( dx * dx + dy * dy
                    < static_cast<int64_t>( MIN_ROUTE_LENGTH_NM ) * MIN_ROUTE_LENGTH_NM )
                {
                    continue;
                }

                VECTOR2I keyStart = start;
                VECTOR2I keyEnd = end;

                if( std::tie( keyEnd.x, keyEnd.y )
                    < std::tie( keyStart.x, keyStart.y ) )
                {
                    std::swap( keyStart, keyEnd );
                }

                if( p2.is_arc )
                {
                    VECTOR2I center = ScalePoint( p2.arc.cx, p2.arc.cy );
                    long long sweep =
                            std::llround( std::abs( p2.arc.delta_angle ) * 1000000.0 );

                    ARC_ROUTE_KEY key{
                        netCode, static_cast<int>( trackLayer ), trackWidth,
                        keyStart.x, keyStart.y, keyEnd.x, keyEnd.y,
                        center.x, center.y, sweep
                    };

                    if( !emittedArcRoutes.insert( key ).second )
                    {
                        ++duplicatePhysicalRoutes;
                        continue;
                    }

                    SHAPE_ARC shapeArc = MakeMidpointArc( p1, p2, trackWidth );
                    PCB_ARC* arc = new PCB_ARC( m_board, &shapeArc );

                    if( net )
                        arc->SetNet( net );

                    arc->SetWidth( trackWidth );
                    arc->SetLayer( trackLayer );
                    m_board->Add( arc );
                }
                else
                {
                    STRAIGHT_ROUTE_KEY key{
                        netCode, static_cast<int>( trackLayer ), trackWidth,
                        keyStart.x, keyStart.y, keyEnd.x, keyEnd.y
                    };

                    if( !emittedStraightRoutes.insert( key ).second )
                    {
                        ++duplicatePhysicalRoutes;
                        continue;
                    }

                    PCB_TRACK* track = new PCB_TRACK( m_board );

                    if( net )
                        track->SetNet( net );

                    track->SetWidth( trackWidth );
                    track->SetLayer( trackLayer );
                    track->SetStart( start );
                    track->SetEnd( end );
                    m_board->Add( track );
                }
            }
        }
    }

    if( duplicatePhysicalRoutes > 0 && m_reporter )
    {
        m_reporter->Report(
                wxString::Format(
                        _( "Collapsed %zu duplicate PADS physical route segments." ),
                        duplicatePhysicalRoutes ),
                RPT_SEVERITY_INFO );
    }

    return duplicatePhysicalRoutes;
}

size_t PADS_PCB_CONVERTER::LoadVias(
        const std::vector<PADS_IO::ROUTE>& aRoutes,
        const VIA_LOAD_OPTIONS& aOptions )
{
    using VIA_KEY = std::tuple<int, int, int, int, int, int, int, int, int, int>;

    std::set<VIA_KEY> emittedVias;
    size_t duplicatePhysicalVias = 0;

    for( const PADS_IO::ROUTE& route : aRoutes )
    {
        NETINFO_ITEM* net = nullptr;

        if( !route.net_name.empty() )
        {
            net = m_board->FindNet( PADS_COMMON::ConvertInvertedNetName( route.net_name ) );

            if( !net )
                continue;
        }
        else if( !aOptions.allowUnconnected )
        {
            continue;
        }

        const int netCode = net ? net->GetNetCode() : 0;

        for( const PADS_IO::VIA& viaDef : route.vias )
        {
            if( aOptions.excludedNames.count( viaDef.name ) )
                continue;

            VECTOR2I viaPos = ScalePoint( viaDef.location.x, viaDef.location.y );

            if( aOptions.excludedPositions.count( { viaPos.x, viaPos.y } ) )
                continue;

            if( viaDef.stack.empty() )
                continue;

            int frontWidth = -1;
            int innerWidth = -1;
            int backWidth = -1;

            for( const PADS_IO::PAD_STACK_LAYER& stackLayer : viaDef.stack )
            {
                if( stackLayer.sizeA <= 0.0 || !PADS_IO::IsCopperPadRow( stackLayer ) )
                    continue;

                int width = ScaleSize( stackLayer.sizeA );

                if( aOptions.minimumSize > 0 )
                    width = std::max( width, aOptions.minimumSize );

                if( stackLayer.layer == PADS_LAYER_MAPPER::LAYER_PAD_STACK_TOP )
                    frontWidth = width;
                else if( stackLayer.layer == PADS_LAYER_MAPPER::LAYER_PAD_STACK_INNER )
                    innerWidth = width;
                else if( stackLayer.layer == PADS_LAYER_MAPPER::LAYER_PAD_STACK_BOTTOM )
                    backWidth = width;
            }

            if( frontWidth <= 0 && innerWidth <= 0 && backWidth <= 0 )
                continue;

            int drill = ScaleSize( viaDef.stack.front().drill );

            if( aOptions.minimumSize > 0 )
                drill = std::max( drill, aOptions.minimumSize );

            PCB_LAYER_ID startLayer = GetMappedLayer( viaDef.start_layer );
            PCB_LAYER_ID endLayer = GetMappedLayer( viaDef.end_layer );

            if( !IsCopperLayer( startLayer ) || !IsCopperLayer( endLayer )
                || startLayer == endLayer )
            {
                if( m_reporter )
                {
                    m_reporter->Report(
                            wxString::Format(
                                    _( "Skipped a via on net '%s' with an unusable "
                                       "PADS layer span %d,%d." ),
                                    PADS_COMMON::ConvertText( route.net_name ),
                                    viaDef.start_layer, viaDef.end_layer ),
                            RPT_SEVERITY_WARNING );
                }

                continue;
            }

            VIATYPE viaType;

            if( ( startLayer == F_Cu && endLayer == B_Cu )
                || ( startLayer == B_Cu && endLayer == F_Cu ) )
            {
                viaType = VIATYPE::THROUGH;
            }
            else if( std::abs( viaDef.start_layer - viaDef.end_layer ) == 1
                     && ( startLayer == F_Cu || startLayer == B_Cu
                          || endLayer == F_Cu || endLayer == B_Cu ) )
            {
                viaType = VIATYPE::MICROVIA;
            }
            else if( startLayer == F_Cu || startLayer == B_Cu
                     || endLayer == F_Cu || endLayer == B_Cu )
            {
                viaType = VIATYPE::BLIND;
            }
            else
            {
                viaType = VIATYPE::BURIED;
            }

            const int keyLayerA = std::min( static_cast<int>( startLayer ),
                                            static_cast<int>( endLayer ) );
            const int keyLayerB = std::max( static_cast<int>( startLayer ),
                                            static_cast<int>( endLayer ) );

            VIA_KEY key{
                netCode, viaPos.x, viaPos.y, keyLayerA, keyLayerB,
                static_cast<int>( viaType ), drill,
                frontWidth, innerWidth, backWidth
            };

            if( !emittedVias.insert( key ).second )
            {
                ++duplicatePhysicalVias;
                continue;
            }

            std::unique_ptr<PCB_VIA> via = std::make_unique<PCB_VIA>( m_board );

            if( net )
                via->SetNet( net );

            via->SetPosition( viaPos );
            via->Padstack().SetShape( PAD_SHAPE::CIRCLE, PADSTACK::ALL_LAYERS );

            if( frontWidth > 0 && frontWidth == innerWidth && innerWidth == backWidth )
            {
                via->SetPadstackMode( PADSTACK::MODE::NORMAL );
                via->SetWidth( PADSTACK::ALL_LAYERS, frontWidth );
            }
            else
            {
                via->Padstack().SetMode( PADSTACK::MODE::FRONT_INNER_BACK );

                if( frontWidth > 0 )
                    via->SetWidth( F_Cu, frontWidth );

                if( innerWidth > 0 )
                    via->SetWidth( PADSTACK::INNER_LAYERS, innerWidth );

                if( backWidth > 0 )
                    via->SetWidth( B_Cu, backWidth );
            }

            via->SetDrill( drill );
            via->SetViaType( viaType );
            via->SetLayerPair( startLayer, endLayer );

            // Common semantic PADS attribute mapping. Both ASCII and binary
            // parsers normalize CAM.Solder mask.Adjust to a QUANTITY in metres.
            // Missing attribute means inherit the board default.
            for( const PADS_IO::PADS_TYPED_ATTRIBUTE& attribute : viaDef.attributes )
            {
                if( attribute.name != "CAM.Solder mask.Adjust"
                    || attribute.type != PADS_IO::PADS_ATTRIBUTE_TYPE::QUANTITY )
                {
                    continue;
                }

                const double* quantityMeters = std::get_if<double>( &attribute.value );

                if( !quantityMeters )
                    continue;

                const int margin = pcbIUScale.mmToIU( *quantityMeters * 1000.0 );

                if( via->IsOnLayer( F_Cu ) )
                {
                    const bool tented = via->GetWidth( F_Cu ) + margin <= 0;
                    via->Padstack().FrontOuterLayers().has_solder_mask = tented;
                }

                if( via->IsOnLayer( B_Cu ) )
                {
                    const bool tented = via->GetWidth( B_Cu ) + margin <= 0;
                    via->Padstack().BackOuterLayers().has_solder_mask = tented;
                }

                break;
            }

            m_board->Add( via.release() );
        }
    }

    if( duplicatePhysicalVias > 0 && m_reporter )
    {
        m_reporter->Report(
                wxString::Format(
                        _( "Collapsed %zu duplicate PADS physical vias." ),
                        duplicatePhysicalVias ),
                RPT_SEVERITY_INFO );
    }

    return duplicatePhysicalVias;
}



void PADS_PCB_CONVERTER::LoadTeardrops(
        const std::vector<PADS_IO::ROUTE>& aRoutes,
        bool aImportMetadata, bool aGenerateCopper )
{
    // Shared PADS/KiCad hybrid teardrop conversion v1.12.
    // PADS owns the parameters per route end.  KiCad owns them per pad/via, so first
    // recover every concrete connection and then decide whether an anchor is uniform.
    struct IMPORTED_TD_KEY
    {
        double width = 0.0;
        double length = 0.0;
        char   shape = 'D';
        bool   adjustable = false;

        bool operator==( const IMPORTED_TD_KEY& aOther ) const
        {
            // PADS Default shapes v1.16: compare shapes independently.
            // Auto Adjust has no exact KiCad equivalent and is metadata only.
            return width == aOther.width && length == aOther.length
                   && shape == aOther.shape;
        }
    };

    struct IMPORTED_TD_CONNECTION
    {
        PCB_TRACK*             source = nullptr;
        BOARD_ITEM*            anchor = nullptr;
        VECTOR2I               anchorPos;
        PCB_LAYER_ID           layer = UNDEFINED_LAYER;
        NETINFO_ITEM*          net = nullptr;
        IMPORTED_TD_KEY        key;
        std::string            originalSpec;
        bool                   previous = false;
        bool                   logicalSideKnown = true;
        char                   physicalEndpoint = '\0';
        bool                   persistentAnchor = false;
        bool                   trackNodeAnchor = false;
    };

    std::vector<IMPORTED_TD_CONNECTION> importedConnections;
    size_t tdUnmatched = 0;
    size_t tdDefaultOmitted = 0;

    for( const PADS_IO::ROUTE& route : aRoutes )
    {
        NETINFO_ITEM* net =
                m_board->FindNet( PADS_COMMON::ConvertInvertedNetName( route.net_name ) );

        if( !net )
            continue;

        for( const PADS_IO::TEARDROP& td : route.teardrops )
        {
            const VECTOR2I anchorPos = ScalePoint( td.x, td.y );

            auto collectConnection =
                    [&]( bool aPrevious )
                    {
                        if( !( aPrevious ? td.previous_connected : td.next_connected ) )
                        {
                            ++tdUnmatched;
                            return;
                        }

                        PCB_LAYER_ID layer =
                                GetMappedLayer( aPrevious ? td.previous_layer : td.next_layer );

                        if( !IsCopperLayer( layer ) )
                        {
                            ++tdUnmatched;
                            return;
                        }

                        const auto& neighbour = aPrevious ? td.previous_point : td.next_point;
                        VECTOR2I outside = ScalePoint( neighbour.x, neighbour.y );
                        PCB_TRACK* source = nullptr;

                        for( PCB_TRACK* item : m_board->Tracks() )
                        {
                            if( item->Type() != PCB_TRACE_T
                                || item->GetNetCode() != net->GetNetCode()
                                || item->GetLayer() != layer )
                            {
                                continue;
                            }

                            if( ( item->GetStart() == anchorPos && item->GetEnd() == outside )
                                || ( item->GetEnd() == anchorPos && item->GetStart() == outside ) )
                            {
                                source = item;
                                break;
                            }
                        }

                        if( !source )
                        {
                            ++tdUnmatched;
                            return;
                        }

                        if( aImportMetadata )
                        {
                            // PADS binary per-track teardrop metadata v1.22.  Preserve
                            // this before geometry/anchor filtering: a future plugin
                            // must also see ends that this importer cannot render.
                            // P/N is route adjacency; Start/End is the corresponding
                            // endpoint of the actual KiCad segment.
                            const bool metadataAtStart = source->GetStart() == anchorPos;
                            const wxString metadataPrefix =
                                    metadataAtStart ? wxS( "PADS Teardrop Start " )
                                                    : wxS( "PADS Teardrop End " );
                            const char metadataShape =
                                    aPrevious ? td.previous_shape : td.next_shape;
                            const bool metadataAdjustable =
                                    aPrevious ? td.previous_adjustable : td.next_adjustable;
                            const int metadataFlags =
                                    aPrevious ? td.previous_flags : td.next_flags;
                            const double metadataWidth =
                                    aPrevious ? td.previous_width : td.next_width;
                            const double metadataLength =
                                    aPrevious ? td.previous_length : td.next_length;

                            source->SetCustomProperty(
                                    wxS( "PADS Teardrop Metadata Version" ),
                                    td.logical_side_known ? wxS( "1" ) : wxS( "2" ) );

                            if( td.logical_side_known )
                            {
                                source->SetCustomProperty( metadataPrefix + wxS( "Side" ),
                                                           aPrevious ? wxS( "P" )
                                                                     : wxS( "N" ) );
                            }
                            else if( td.physical_endpoint != '\0' )
                            {
                                source->SetCustomProperty(
                                        metadataPrefix + wxS( "Physical Endpoint" ),
                                        td.physical_endpoint == 'S' ? wxS( "START" )
                                                                    : wxS( "END" ) );
                            }
                            source->SetCustomProperty(
                                    metadataPrefix + wxS( "Anchor" ),
                                    wxString::Format( wxS( "%lld,%lld" ),
                                                      static_cast<long long>( anchorPos.x ),
                                                      static_cast<long long>( anchorPos.y ) ) );
                            source->SetCustomProperty(
                                    metadataPrefix + wxS( "Width Ratio" ),
                                    wxString::FromUTF8(
                                            fmt::format( "{:.17g}", metadataWidth ).c_str() ) );
                            source->SetCustomProperty(
                                    metadataPrefix + wxS( "Length Ratio" ),
                                    wxString::FromUTF8(
                                            fmt::format( "{:.17g}", metadataLength ).c_str() ) );
                            source->SetCustomProperty( metadataPrefix + wxS( "Shape" ),
                                                       wxString::Format( wxS( "%c" ),
                                                                         metadataShape ) );
                            source->SetCustomProperty( metadataPrefix + wxS( "Auto Adjust" ),
                                                       metadataAdjustable ? wxS( "1" )
                                                                          : wxS( "0" ) );
                            source->SetCustomProperty( metadataPrefix + wxS( "Flags" ),
                                                       wxString::Format( wxS( "%d" ),
                                                                         metadataFlags ) );

                            if( !td.original_spec.empty() )
                            {
                                source->SetCustomProperty(
                                        metadataPrefix + wxS( "Original" ),
                                        wxString::FromUTF8( td.original_spec.c_str() ) );
                            }

                        }

                        if( !aGenerateCopper )
                            return;

                        BOARD_ITEM* anchor = nullptr;
                        bool persistentAnchor = false;
                        bool trackNodeAnchor = false;
                        int anchorSize = 0;

                        for( FOOTPRINT* fp : m_board->Footprints() )
                        {
                            for( PAD* pad : fp->Pads() )
                            {
                                if( pad->GetPosition() == anchorPos
                                    && pad->GetNetCode() == net->GetNetCode()
                                    && pad->IsOnLayer( layer ) )
                                {
                                    anchor = pad;
                                    persistentAnchor = true;
                                    VECTOR2I sz = pad->GetSize( layer );
                                    anchorSize = std::max( 1, std::min( sz.x, sz.y ) );
                                    break;
                                }
                            }

                            if( anchor )
                                break;
                        }

                        if( !anchor )
                        {
                            for( PCB_TRACK* item : m_board->Tracks() )
                            {
                                if( item->Type() != PCB_VIA_T )
                                    continue;

                                PCB_VIA* via = static_cast<PCB_VIA*>( item );

                                if( via->GetPosition() == anchorPos
                                    && via->GetNetCode() == net->GetNetCode()
                                    && via->IsOnLayer( layer ) )
                                {
                                    anchor = via;
                                    persistentAnchor = true;
                                    anchorSize = via->GetWidth( layer );
                                    break;
                                }
                            }
                        }

                        if( !anchor )
                        {
                            for( PCB_TRACK* item : m_board->Tracks() )
                            {
                                if( item->Type() == PCB_TRACE_T
                                    && item != source
                                    && item->GetNetCode() == net->GetNetCode()
                                    && item->GetLayer() == layer
                                    && ( item->GetStart() == anchorPos
                                         || item->GetEnd() == anchorPos )
                                    && item->GetWidth() > anchorSize )
                                {
                                    anchor = item;
                                    anchorSize = item->GetWidth();
                                }
                            }

                            trackNodeAnchor = true;
                        }

                        if( !anchor || anchorSize <= 0 )
                        {
                            ++tdUnmatched;
                            return;
                        }

                        // PADS Default is a real teardrop on circular/oval pads and
                        // vias, but the tested square/rectangular pads do not render it.
                        // Test the copper shape on this layer, after finding the anchor.
                        // Leave L/C independent of this Default-only rule.
                        if( ( aPrevious ? td.previous_shape : td.next_shape ) == 'D' )
                        {
                            bool roundedAnchor = anchor->Type() == PCB_VIA_T;

                            if( anchor->Type() == PCB_PAD_T )
                            {
                                PAD* pad = static_cast<PAD*>( anchor );
                                PAD_SHAPE padShape = pad->GetShape( layer );
                                roundedAnchor = padShape == PAD_SHAPE::CIRCLE
                                                || padShape == PAD_SHAPE::ROUNDRECT;

                                // PADS Default oval cap rule v1.18. A stadium-shaped
                                // pad has straight sides between its semicircular ends.
                                // Rotate the route direction into the pad's local frame
                                // (the same convention used by KiCad's oval geometry).
                                if( padShape == PAD_SHAPE::OVAL )
                                {
                                    VECTOR2I direction = outside - pad->GetPosition();
                                    RotatePoint( direction, pad->GetOrientation() );
                                    VECTOR2I size = pad->GetSize( layer );
                                    double dx = std::abs( static_cast<double>( direction.x ) );
                                    double dy = std::abs( static_cast<double>( direction.y ) );

                                    if( size.x > size.y )
                                    {
                                        // At the horizontal side y = size.y/2, the
                                        // end cap starts at x = (size.x-size.y)/2.
                                        roundedAnchor = dx * size.y
                                                        > dy * ( size.x - size.y );
                                    }
                                    else if( size.y > size.x )
                                    {
                                        roundedAnchor = dy * size.x
                                                        > dx * ( size.y - size.x );
                                    }
                                    else
                                    {
                                        roundedAnchor = true;
                                    }
                                }
                            }

                            if( !roundedAnchor )
                            {
                                ++tdDefaultOmitted;
                                return;
                            }
                        }

                        IMPORTED_TD_CONNECTION connection;
                        connection.source = source;
                        connection.anchor = anchor;
                        connection.anchorPos = anchorPos;
                        connection.layer = layer;
                        connection.net = net;
                        connection.previous = aPrevious;
                        connection.logicalSideKnown = td.logical_side_known;
                        connection.physicalEndpoint = td.physical_endpoint;
                        connection.persistentAnchor = persistentAnchor;
                        connection.trackNodeAnchor = trackNodeAnchor;
                        connection.originalSpec = td.original_spec;
                        connection.key.width = aPrevious ? td.previous_width : td.next_width;
                        connection.key.length = aPrevious ? td.previous_length : td.next_length;
                        connection.key.shape = aPrevious ? td.previous_shape : td.next_shape;
                        connection.key.adjustable =
                                aPrevious ? td.previous_adjustable : td.next_adjustable;
                        importedConnections.push_back( std::move( connection ) );
                    };

            if( td.has_previous )
                collectConnection( true );

            if( td.has_next )
                collectConnection( false );
        }
    }

    std::map<BOARD_ITEM*, std::vector<size_t>> anchorConnections;

    for( size_t i = 0; i < importedConnections.size(); ++i )
    {
        if( importedConnections[i].persistentAnchor )
            anchorConnections[importedConnections[i].anchor].push_back( i );
    }

    auto makeParams =
            []( const IMPORTED_TD_KEY& aKey )
            {
                TEARDROP_PARAMETERS params;
                params.m_Enabled = true;
                params.SetTeardropSizeRatio( aKey.length / 100.0, aKey.width / 100.0 );
                params.m_CurvedEdges = aKey.shape == 'C';
                params.SetTeardropMaxSize( 0, 0 );
                params.m_WidthtoSizeFilterRatio = 1.0;
                params.m_TdOnPadsInZones = true;
                // PADS A is retained in metadata only. Use KiCad's normal
                // short-segment setting independently of the original A flag.
                params.m_AllowUseTwoTracks = true;
                return params;
            };

    std::set<BOARD_ITEM*> nativeAnchors;
    size_t tdNativePads = 0;
    size_t tdNativeVias = 0;
    size_t tdDivergentAnchors = 0;

    for( const auto& [anchor, indices] : anchorConnections )
    {
        if( indices.empty() )
            continue;

        const IMPORTED_TD_KEY& first = importedConnections[indices.front()].key;
        bool uniform = true;
        std::set<PCB_TRACK*> specifiedTracks;

        for( size_t index : indices )
        {
            const IMPORTED_TD_CONNECTION& connection = importedConnections[index];
            uniform = uniform && connection.key == first;
            specifiedTracks.insert( connection.source );
        }

        // Native pad/via parameters affect every connected trace.  Do not use them when
        // PADS enabled the teardrop on only a subset of those traces.
        std::set<PCB_TRACK*> eligibleTracks;
        const IMPORTED_TD_CONNECTION& sample = importedConnections[indices.front()];

        for( PCB_TRACK* item : m_board->Tracks() )
        {
            if( item->Type() != PCB_TRACE_T
                || item->GetNetCode() != sample.net->GetNetCode()
                || ( item->GetStart() != sample.anchorPos && item->GetEnd() != sample.anchorPos ) )
            {
                continue;
            }

            bool onAnchorLayer = false;

            if( anchor->Type() == PCB_PAD_T )
                onAnchorLayer = static_cast<PAD*>( anchor )->IsOnLayer( item->GetLayer() );
            else if( anchor->Type() == PCB_VIA_T )
                onAnchorLayer = static_cast<PCB_VIA*>( anchor )->IsOnLayer( item->GetLayer() );

            if( onAnchorLayer )
                eligibleTracks.insert( item );
        }

        uniform = uniform && specifiedTracks == eligibleTracks;

        if( !uniform )
        {
            ++tdDivergentAnchors;
            continue;
        }

        TEARDROP_PARAMETERS params = makeParams( first );

        if( anchor->Type() == PCB_PAD_T )
        {
            static_cast<PAD*>( anchor )->GetTeardropParams() = params;
            ++tdNativePads;
        }
        else
        {
            static_cast<PCB_VIA*>( anchor )->GetTeardropParams() = params;
            ++tdNativeVias;
        }

        nativeAnchors.insert( anchor );
    }

    size_t tdNativeZones = 0;
    size_t tdPerConnectionZones = 0;
    size_t tdNativeSkipped = 0;
    std::set<std::vector<int>> tdEmittedContours;
    TEARDROP_MANAGER nativeTeardrops( m_board, nullptr );
    nativeTeardrops.BuildTrackCaches();

    for( const IMPORTED_TD_CONNECTION& connection : importedConnections )
    {
        TEARDROP_PARAMETERS params = makeParams( connection.key );
        bool nativeAnchor = nativeAnchors.contains( connection.anchor );
        const auto variant = connection.trackNodeAnchor
                ? TEARDROP_MANAGER::TD_TYPE_TRACKEND
                : TEARDROP_MANAGER::TD_TYPE_PADVIA;
        std::unique_ptr<ZONE> generated( nativeTeardrops.BuildImportedTeardrop(
                params, connection.source, connection.anchor, connection.anchorPos, variant ) );

        if( !generated )
        {
            ++tdNativeSkipped;
            continue;
        }

        const SHAPE_LINE_CHAIN& contour = generated->Outline()->COutline( 0 );
        std::vector<int> contourKey = { connection.net->GetNetCode(),
                                        static_cast<int>( connection.layer ) };

        for( int i = 0; i < contour.PointCount(); ++i )
        {
            contourKey.push_back( contour.CPoint( i ).x );
            contourKey.push_back( contour.CPoint( i ).y );
        }

        if( !tdEmittedContours.insert( contourKey ).second )
            continue;

        ZONE* zone = generated.get();

        // PADS static incompatible teardrops v1.13.
        // Preserve per-connection copper without exposing it to KiCad's native
        // teardrop updater/remover. Use a normal zone's default area type rather
        // than relying on the numeric value of the enum.
        if( !nativeAnchor )
        {
            ZONE ordinaryZone( m_board );
            zone->SetTeardropAreaType( ordinaryZone.GetTeardropAreaType() );

            // Prevent the native updater from adding teardrops on this same anchor.
            // The user can explicitly enable native parameters after deleting the
            // imported copper if a shared pad/via configuration is desired.
            if( connection.persistentAnchor )
            {
                if( connection.anchor->Type() == PCB_PAD_T )
                    static_cast<PAD*>( connection.anchor )->GetTeardropParams().m_Enabled = false;
                else if( connection.anchor->Type() == PCB_VIA_T )
                    static_cast<PCB_VIA*>( connection.anchor )->GetTeardropParams().m_Enabled = false;
            }
        }
        zone->SetCustomProperty( wxS( "PADS Storage" ),
                                 nativeAnchor ? wxS( "KiCad native anchor" )
                                              : wxS( "Per-connection" ) );
        if( connection.logicalSideKnown )
        {
            zone->SetCustomProperty( wxS( "PADS Side" ),
                                     connection.previous ? wxS( "P" ) : wxS( "N" ) );
        }
        else if( connection.physicalEndpoint != '\0' )
        {
            zone->SetCustomProperty(
                    wxS( "PADS Physical Endpoint" ),
                    connection.physicalEndpoint == 'S' ? wxS( "START" ) : wxS( "END" ) );
        }
        zone->SetCustomProperty( wxS( "PADS Width" ),
                                 wxString::FromUTF8(
                                         fmt::format( "{}", connection.key.width ).c_str() ) );
        zone->SetCustomProperty( wxS( "PADS Length" ),
                                 wxString::FromUTF8(
                                         fmt::format( "{}", connection.key.length ).c_str() ) );
        zone->SetCustomProperty( wxS( "PADS Shape" ),
                                 wxString::Format( wxS( "%c" ), connection.key.shape ) );
        zone->SetCustomProperty( wxS( "PADS Adjustable" ),
                                 connection.key.adjustable ? wxS( "yes" ) : wxS( "no" ) );

        if( !connection.originalSpec.empty() )
        {
            zone->SetCustomProperty(
                    wxS( "PADS Original" ),
                    wxString::FromUTF8( connection.originalSpec.c_str() ) );
        }

        zone->SetNeedRefill( false );
        zone->SetAssignedPriority( 600 );
        m_board->Add( generated.release() );

        if( nativeAnchor )
            ++tdNativeZones;
        else
            ++tdPerConnectionZones;
    }

    if( m_reporter )
    {
        m_reporter->Report(
                wxString::Format(
                        _( "PADS hybrid teardrops: %zu native pad anchors, %zu native via anchors, "
                           "%zu divergent anchors; %zu native zones, %zu per-connection zones, "
                           "%zu unmatched/skipped; %zu Default ends omitted (v1.16 shapes)" ),
                        tdNativePads, tdNativeVias, tdDivergentAnchors, tdNativeZones,
                        tdPerConnectionZones, tdUnmatched + tdNativeSkipped,
                        tdDefaultOmitted ),
                ( tdUnmatched || tdNativeSkipped ) ? RPT_SEVERITY_WARNING : RPT_SEVERITY_INFO );
    }
}


void PADS_PCB_CONVERTER::LoadTexts( const std::vector<PADS_IO::TEXT>& aTexts )
{
    for( const PADS_IO::TEXT& padsText : aTexts )
    {
        PCB_LAYER_ID textLayer = GetMappedLayer( padsText.layer );

        if( textLayer == UNDEFINED_LAYER )
        {
            if( m_reporter )
            {
                m_reporter->Report( wxString::Format( _( "Text on unmapped layer %d assigned to Comments layer" ),
                                                      padsText.layer ),
                                    RPT_SEVERITY_WARNING );
            }

            textLayer = Cmts_User;
        }

        PCB_TEXT* text = new PCB_TEXT( m_board );
        text->SetText( PADS_COMMON::ConvertText( padsText.content ) );

        // PADS text cell height includes internal leading and descender space.
        // Scale factors calibrated to match PADS rendered character dimensions.
        int scaledSize = ScaleSize( padsText.height );

        if( m_padsRomansimFont )
        {
            text->SetTextSize( VECTOR2I( scaledSize, scaledSize ) );
        }
        else
        {
            int charHeight = static_cast<int>( scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextHeightScale );
            int charWidth = static_cast<int>( scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextWidthScale );
            text->SetTextSize( VECTOR2I( charWidth, charHeight ) );
        }

        if( padsText.width > 0 )
            text->SetTextThickness( ScaleSize( padsText.width ) );

        EDA_ANGLE textAngle( padsText.rotation, DEGREES_T );
        text->SetTextAngle( textAngle );

        // PADS binary direct-import test v2.3: PADS coordinates are already anchors.
        //
        // X is the left edge for LEFT, the center for CENTER and the right edge
        // for RIGHT. KiCad represents the same model with SetPosition() plus
        // horizontal/vertical justification, so no fixed anchor correction belongs here.
        text->SetPosition( ScalePoint( padsText.location.x, padsText.location.y ) );

        // PADS Romansim v3.6 anchor metric correction.
        if( m_padsRomansimFont )
        {
            VECTOR2I metricShift = GetPadsRomansimAnchorCorrection(
                    padsText.vjust, scaledSize, text->GetTextThickness(), padsText.mirrored );
            RotatePoint( metricShift, textAngle );
            text->SetPosition( text->GetPosition() + metricShift );
        }

        if( padsText.hjust == "LEFT" )
            text->SetHorizJustify( GR_TEXT_H_ALIGN_LEFT );
        else if( padsText.hjust == "RIGHT" )
            text->SetHorizJustify( GR_TEXT_H_ALIGN_RIGHT );
        else
            text->SetHorizJustify( GR_TEXT_H_ALIGN_CENTER );

        if( padsText.vjust == "UP" )
            text->SetVertJustify( GR_TEXT_V_ALIGN_TOP );
        else if( padsText.vjust == "DOWN" )
            text->SetVertJustify( GR_TEXT_V_ALIGN_BOTTOM );
        else
            text->SetVertJustify( GR_TEXT_V_ALIGN_CENTER );

        text->SetKeepUpright( false );
        text->SetLayer( textLayer );

        // Honor the PADS back-side mirror flag.
        text->SetMirrored( padsText.mirrored );

        // PADS binary direct-import test v2.5: bbox-fit rotated free text.
        //
        // PADS serializes the final world-axis-aligned bounding box of the rendered
        // text, after rotation and including stroke.  Fit the KiCad rendering directly
        // against that AABB.  At arbitrary angles the measured AABB width depends on
        // both text-size X and Y (and likewise for height), so use a small numerical
        // 2x2 Jacobian instead of applying independent width/height scale ratios.
        if( !m_padsRomansimFont && padsText.has_bbox )
        {
            const double padsWidth = padsText.bbox_max.x - padsText.bbox_min.x;
            const double padsHeight = padsText.bbox_max.y - padsText.bbox_min.y;
            const int    targetWidth = ScaleSize( padsWidth );
            const int    targetHeight = ScaleSize( padsHeight );

            if( targetWidth > 0 && targetHeight > 0 )
            {
                // PADS Y increases upward while KiCad Y increases downward, therefore
                // source minX/maxY is the KiCad top-left corner of the target world AABB.
                const VECTOR2I targetTopLeft =
                        ScalePoint( padsText.bbox_min.x, padsText.bbox_max.y );

                // The fixed stroke width means bbox size is not exactly proportional to
                // glyph size.  Newton iterations on the actual KiCad renderer converge
                // quickly while naturally handling 90/123/180 degree rotations.
                for( int pass = 0; pass < 6; ++pass )
                {
                    const BOX2I currentBox = text->GetBoundingBox();

                    if( currentBox.GetWidth() <= 0 || currentBox.GetHeight() <= 0 )
                        break;

                    const double errW = static_cast<double>( currentBox.GetWidth() - targetWidth );
                    const double errH = static_cast<double>( currentBox.GetHeight() - targetHeight );
                    const double tolerance = 1000.0; // 1 um in KiCad internal nanometres

                    if( std::abs( errW ) <= tolerance && std::abs( errH ) <= tolerance )
                        break;

                    const VECTOR2I size = text->GetTextSize();
                    const int stepX = std::max( 1000, std::max( 1, size.x / 128 ) );
                    const int stepY = std::max( 1000, std::max( 1, size.y / 128 ) );

                    text->SetTextSize( VECTOR2I( size.x + stepX, size.y ) );
                    const BOX2I boxX = text->GetBoundingBox();

                    text->SetTextSize( VECTOR2I( size.x, size.y + stepY ) );
                    const BOX2I boxY = text->GetBoundingBox();

                    text->SetTextSize( size );

                    if( boxX.GetWidth() <= 0 || boxX.GetHeight() <= 0
                        || boxY.GetWidth() <= 0 || boxY.GetHeight() <= 0 )
                    {
                        break;
                    }

                    const double j00 = static_cast<double>( boxX.GetWidth() - currentBox.GetWidth() ) / stepX;
                    const double j10 = static_cast<double>( boxX.GetHeight() - currentBox.GetHeight() ) / stepX;
                    const double j01 = static_cast<double>( boxY.GetWidth() - currentBox.GetWidth() ) / stepY;
                    const double j11 = static_cast<double>( boxY.GetHeight() - currentBox.GetHeight() ) / stepY;
                    const double det = j00 * j11 - j01 * j10;

                    int newX = size.x;
                    int newY = size.y;

                    if( std::abs( det ) > 1e-6 )
                    {
                        // Solve J * delta = -error.
                        double deltaX = ( -j11 * errW + j01 * errH ) / det;
                        double deltaY = (  j10 * errW - j00 * errH ) / det;

                        // Limit each Newton step to avoid a noisy finite-difference
                        // derivative producing a wild jump on unusual glyph strings.
                        const double maxStepX = std::max( 1000.0, static_cast<double>( size.x ) * 0.50 );
                        const double maxStepY = std::max( 1000.0, static_cast<double>( size.y ) * 0.50 );
                        deltaX = std::clamp( deltaX, -maxStepX, maxStepX );
                        deltaY = std::clamp( deltaY, -maxStepY, maxStepY );

                        newX = std::max( 1, KiROUND( static_cast<double>( size.x ) + deltaX ) );
                        newY = std::max( 1, KiROUND( static_cast<double>( size.y ) + deltaY ) );
                    }
                    else
                    {
                        // Near 45/135 degrees the world AABB is intrinsically unable to
                        // distinguish local X from Y: both dimensions depend mainly on
                        // their sum.  Preserve the current aspect ratio and fit uniformly.
                        const double scaleW = static_cast<double>( targetWidth ) / currentBox.GetWidth();
                        const double scaleH = static_cast<double>( targetHeight ) / currentBox.GetHeight();
                        const double uniformScale = std::sqrt( std::max( 1e-12, scaleW * scaleH ) );

                        newX = std::max( 1, KiROUND( static_cast<double>( size.x ) * uniformScale ) );
                        newY = std::max( 1, KiROUND( static_cast<double>( size.y ) * uniformScale ) );
                    }

                    if( std::abs( newX - size.x ) <= 1 && std::abs( newY - size.y ) <= 1 )
                        break;

                    text->SetTextSize( VECTOR2I( newX, newY ) );
                }

                const BOX2I fittedBox = text->GetBoundingBox();

                if( fittedBox.GetWidth() > 0 && fittedBox.GetHeight() > 0 )
                {
                    const VECTOR2I delta( targetTopLeft.x - fittedBox.GetLeft(),
                                          targetTopLeft.y - fittedBox.GetTop() );
                    text->SetPosition( text->GetPosition() + delta );
                }
            }
        }

        m_board->Add( text );
    }
}


void PADS_PCB_CONVERTER::LoadKeepouts( const std::vector<PADS_IO::KEEPOUT>& aKeepouts )
{
    int keepoutIndex = 0;

    for( const PADS_IO::KEEPOUT& ko : aKeepouts )
    {
        if( ko.outline.size() < 3 )
            continue;

        ZONE* zone = new ZONE( m_board );
        zone->SetIsRuleArea( true );

        if( ko.layers.empty() )
        {
            zone->SetLayerSet( LSET::AllCuMask() );
        }
        else if( ko.layers.size() == 1 )
        {
            PCB_LAYER_ID koLayer = GetMappedLayer( ko.layers[0] );

            if( koLayer == UNDEFINED_LAYER )
            {
                if( m_reporter )
                {
                    m_reporter->Report( wxString::Format( _( "Skipping keepout on unmapped layer %d" ), ko.layers[0] ),
                                        RPT_SEVERITY_WARNING );
                }

                delete zone;
                continue;
            }

            zone->SetLayer( koLayer );
        }
        else
        {
            LSET layerSet;

            for( int layer : ko.layers )
            {
                PCB_LAYER_ID mappedLayer = GetMappedLayer( layer );

                if( mappedLayer != UNDEFINED_LAYER )
                    layerSet.set( mappedLayer );
            }

            if( layerSet.none() )
            {
                if( m_reporter )
                    m_reporter->Report( _( "Skipping keepout with no valid layers" ), RPT_SEVERITY_WARNING );

                delete zone;
                continue;
            }

            zone->SetLayerSet( layerSet );
        }

        zone->SetDoNotAllowTracks( ko.no_traces );
        zone->SetDoNotAllowVias( ko.no_vias );
        zone->SetDoNotAllowZoneFills( ko.no_copper );
        zone->SetDoNotAllowFootprints( ko.no_components );
        zone->SetDoNotAllowPads( false );

        wxString typeName;

        switch( ko.type )
        {
        case PADS_IO::KEEPOUT_TYPE::ALL:       typeName = wxT( "Keepout" ); break;
        case PADS_IO::KEEPOUT_TYPE::ROUTE:     typeName = wxT( "RouteKeepout" ); break;
        case PADS_IO::KEEPOUT_TYPE::VIA:       typeName = wxT( "ViaKeepout" ); break;
        case PADS_IO::KEEPOUT_TYPE::COPPER:    typeName = wxT( "CopperKeepout" ); break;
        case PADS_IO::KEEPOUT_TYPE::PLACEMENT: typeName = wxT( "PlacementKeepout" ); break;
        }

        zone->SetZoneName( wxString::Format( wxT( "%s_%d" ), typeName, ++keepoutIndex ) );

        SHAPE_LINE_CHAIN koChain;
        AppendArcPoints( koChain, ko.outline );

        // Close the outline if first and last points don't match
        if( ko.outline.size() > 2 )
        {
            const PADS_IO::ARC_POINT& first = ko.outline.front();
            const PADS_IO::ARC_POINT& last = ko.outline.back();

            if( std::abs( first.x - last.x ) > 0.001 || std::abs( first.y - last.y ) > 0.001 )
                koChain.Append( ScalePoint( first.x, first.y ) );
        }

        koChain.SetClosed( true );
        zone->Outline()->AddOutline( koChain );
        zone->SetBorderDisplayStyle( ZONE_BORDER_DISPLAY_STYLE::DIAGONAL_EDGE, ZONE::GetDefaultHatchPitch(), true );

        m_board->Add( zone );
    }
}


void PADS_PCB_CONVERTER::LoadDimensions( const std::vector<PADS_IO::DIMENSION>& aDimensions )
{
    for( const PADS_IO::DIMENSION& dim : aDimensions )
    {
        if( dim.points.size() < 2 )
            continue;

        PCB_DIM_ALIGNED* dimension = new PCB_DIM_ALIGNED( m_board, PCB_DIM_ALIGNED_T );

        VECTOR2I start = ScalePoint( dim.points[0].x, dim.points[0].y );
        VECTOR2I end = ScalePoint( dim.points[1].x, dim.points[1].y );

        // PADS horizontal/vertical dimensions measure only the X or Y projection.
        // PCB_DIM_ALIGNED measures along the start-to-end direction, so if the base
        // points differ on the non-measured axis the line becomes skewed.
        // Project the end point onto the measurement axis.
        if( dim.is_horizontal )
            end.y = start.y;
        else
            end.x = start.x;

        dimension->SetStart( start );
        dimension->SetEnd( end );

        // The crossbar_pos is the absolute coordinate of the crossbar, so the height is its
        // offset from the start point.
        if( dim.is_horizontal )
            dimension->SetHeight( -ScaleSize( dim.crossbar_pos - dim.points[0].y ) );
        else
            dimension->SetHeight( ScaleSize( dim.crossbar_pos - dim.points[0].x ) );

        PCB_LAYER_ID dimLayer = GetMappedLayer( dim.layer );

        if( dimLayer == UNDEFINED_LAYER || IsCopperLayer( dimLayer ) )
            dimLayer = Cmts_User;

        dimension->SetLayer( dimLayer );

        // PADS text_width is stroke thickness, not character width.
        // Calculate character dimensions from height.
        if( dim.text_height > 0 )
        {
            int scaledSize = ScaleSize( dim.text_height );

            if( m_padsRomansimFont )
            {
                dimension->SetTextSize( VECTOR2I( scaledSize, scaledSize ) );
            }
            else
            {
                int charHeight = static_cast<int>( scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextHeightScale );
                int charWidth = static_cast<int>( scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextWidthScale );
                dimension->SetTextSize( VECTOR2I( charWidth, charHeight ) );
            }

            if( dim.text_width > 0 )
                dimension->SetTextThickness( ScaleSize( dim.text_width ) );
        }

        if( !dim.text.empty() )
        {
            dimension->SetOverrideTextEnabled( true );
            dimension->SetOverrideText( PADS_COMMON::ConvertText( dim.text ) );
        }

        // Both dialects share this converter, so a file-unit constant would be a 3 nm hairline in
        // the binary reader's BASIC mode
        dimension->SetLineThickness( pcbIUScale.mmToIU( 0.127 ) );

        if( dim.rotation != 0.0 )
            dimension->SetTextAngle( EDA_ANGLE( dim.rotation, DEGREES_T ) );

        dimension->Update();
        m_board->Add( dimension );
    }
}


void PADS_PCB_CONVERTER::InheritZoneClearance( ZONE* aZone )
{
    // The board default zone clearance is not a PADS value and would override the imported netclass rules
    aZone->SetLocalClearance( std::optional<int>() );
}


void PADS_PCB_CONVERTER::ApplyPourSettings( ZONE* aZone, const PADS_IO::POUR& aPour, int aMaxPriority,
                                            const PADS_IO::PARAMETERS& aParams )
{
    if( aPour.is_cutout )
    {
        aZone->SetIsRuleArea( true );
        aZone->SetDoNotAllowZoneFills( true );
        aZone->SetDoNotAllowTracks( false );
        aZone->SetDoNotAllowVias( false );
        aZone->SetDoNotAllowPads( false );
        aZone->SetDoNotAllowFootprints( false );
        aZone->SetZoneName( wxString::Format( wxT( "Cutout_%s" ),
                                              PADS_COMMON::ConvertText( aPour.owner_pour ) ) );

        return;
    }

    NETINFO_ITEM* net = m_board->FindNet( PADS_COMMON::ConvertInvertedNetName( aPour.net_name ) );

    if( net )
        aZone->SetNet( net );

    InheritZoneClearance( aZone );

    // PADS fills the lowest priority number on top, KiCad the highest.
    aZone->SetAssignedPriority( aMaxPriority - aPour.priority + 1 );
    aZone->SetMinThickness( ScaleSize( aPour.width ) );

    aZone->SetThermalReliefGap( ScaleSize( aParams.thermal_min_clearance ) );
    aZone->SetThermalReliefSpokeWidth( ScaleSize( aParams.thermal_line_width ) );

    // A PADS pour connects solid by default; a pad asks for spoke relief through its own RT/ST
    // padstack rows, which both importers apply as a per-pad override.
    aZone->SetPadConnection( ZONE_CONNECTION::FULL );
}


void PADS_PCB_CONVERTER::WriteDiffPairRules( const wxString& aFileName,
                                             const std::vector<PADS_IO::DIFF_PAIR_DEF>& aDiffPairs )
{
    if( aDiffPairs.empty() )
        return;

    // The expression tokenizer reads \ before the closing quote as an escaped quote and has no
    // rule that yields a trailing backslash, so only that one shape has no faithful encoding
    auto isSerializable =
            []( const wxString& aName )
            {
                return !aName.EndsWith( wxS( "\\" ) );
            };

    // The name is read back through two layers, so escape for the inner one first. The expression
    // tokenizer takes \' inside a quoted operand and the s-expression lexer takes \\ \" \r \n
    auto escapeOperand =
            []( const wxString& aName )
            {
                wxString out = aName;

                out.Replace( wxS( "'" ), wxS( "\\'" ) );
                out.Replace( wxS( "\\" ), wxS( "\\\\" ) );
                out.Replace( wxS( "\"" ), wxS( "\\\"" ) );
                out.Replace( wxS( "\r" ), wxS( "\\r" ) );
                out.Replace( wxS( "\n" ), wxS( "\\n" ) );

                return out;
            };

    auto escapeSymbol =
            []( const wxString& aName )
            {
                wxString out = aName;

                out.Replace( wxS( "\\" ), wxS( "\\\\" ) );
                out.Replace( wxS( "\"" ), wxS( "\\\"" ) );
                out.Replace( wxS( "\r" ), wxS( "\\r" ) );
                out.Replace( wxS( "\n" ), wxS( "\\n" ) );

                return out;
            };

    wxString customRules = wxT( "(version 2)\n" );
    bool     hasAnyRule = false;

    for( const PADS_IO::DIFF_PAIR_DEF& dp : aDiffPairs )
    {
        if( dp.name.empty() || dp.gap <= 0 || dp.positive_net.empty() || dp.negative_net.empty() )
            continue;

        wxString ruleName = wxString::Format( wxT( "DiffPair_%s" ), PADS_COMMON::ConvertText( dp.name ) );
        wxString posNet = PADS_COMMON::ConvertInvertedNetName( dp.positive_net );
        wxString negNet = PADS_COMMON::ConvertInvertedNetName( dp.negative_net );

        // The rule name is followed by _gap, so only the net names can end the quoted operand
        if( !isSerializable( posNet ) || !isSerializable( negNet ) )
        {
            if( m_reporter )
            {
                m_reporter->Report( wxString::Format( _( "Skipped design rule for differential pair "
                                                         "'%s'; a net name ends with a backslash." ),
                                                      ruleName ),
                                    RPT_SEVERITY_WARNING );
            }

            continue;
        }

        double   gapMm = dp.gap * m_scaleFactor / PADS_UNIT_CONVERTER::MM_TO_NM;
        wxString gapStr = wxString::FromUTF8( FormatDouble2Str( gapMm ) ) + wxT( "mm" );

        customRules += wxString::Format( wxT( "\n(rule \"%s_gap\"\n" )
                                         wxT( "  (condition \"A.NetName == '%s' && B.NetName == '%s'\")\n" )
                                         wxT( "  (constraint clearance (min %s)))\n" ),
                                         escapeSymbol( ruleName ), escapeOperand( posNet ),
                                         escapeOperand( negNet ), gapStr );
        hasAnyRule = true;
    }

    // A file holding only the version header is clutter, so write nothing unless a rule was emitted
    if( !hasAnyRule )
        return;

    wxFileName fn( aFileName );
    fn.SetExt( wxT( "kicad_dru" ) );

    // An import must not destroy rules the user already has. Creating exclusively both refuses an
    // existing file and closes the race a FileExists test would leave open
    wxFile rulesFile;

    {
        // Refusal is expected and reported below, so keep wx from raising its own error
        wxLogNull noLog;
        rulesFile.Open( fn.GetFullPath(), wxFile::write_excl );
    }

    if( !rulesFile.IsOpened() )
    {
        if( m_reporter )
        {
            wxString msg = fn.FileExists() ? _( "Design rules for the imported differential pairs were not "
                                                "written; '%s' already exists." )
                                           : _( "Could not write design rules to '%s'." );

            m_reporter->Report( wxString::Format( msg, fn.GetFullPath() ), RPT_SEVERITY_WARNING );
        }

        return;
    }

    bool written = rulesFile.Write( customRules );

    if( !rulesFile.Close() )
        written = false;

    // A partial sidecar will not parse, and because the file is created exclusively it would also
    // block the next import from writing a good one
    if( !written )
    {
        wxRemoveFile( fn.GetFullPath() );

        if( m_reporter )
        {
            m_reporter->Report( wxString::Format( _( "Could not write design rules to '%s'." ),
                                                  fn.GetFullPath() ),
                                RPT_SEVERITY_WARNING );
        }
    }
}


void PADS_PCB_CONVERTER::ReportStatistics()
{
    if( !m_reporter )
        return;

    size_t trackCount = 0;
    size_t viaCount = 0;

    for( PCB_TRACK* track : m_board->Tracks() )
    {
        if( track->Type() == PCB_VIA_T )
            viaCount++;
        else
            trackCount++;
    }

    m_reporter->Report( wxString::Format( _( "Imported %zu footprints, %d nets, %zu tracks, %zu vias, %zu zones" ),
                                          m_board->Footprints().size(), m_board->GetNetCount(), trackCount, viaCount,
                                          m_board->Zones().size() ),
                        RPT_SEVERITY_INFO );
}
