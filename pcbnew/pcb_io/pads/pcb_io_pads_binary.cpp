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

#include "pcb_io_pads_binary.h"
#include "pads_binary_parser.h"
#include "pads_layer_mapper.h"
#include "pads_pcb_shapes.h"

#include <algorithm>
#include <fmt/format.h>
#include <teardrop/teardrop.h>
#include <map>
#include <memory>
#include <cmath>
#include <functional>
#include <set>

#include <board.h>
#include <pcb_track.h>
#include <footprint.h>
#include <pcb_group.h>
#include <zone.h>

#include <io/pads/pads_unit_converter.h>
#include <io/pads/pads_common.h>

#include <netinfo.h>
#include <wx/log.h>
#include <wx/app.h>
#include <wx/checkbox.h>
#include <wx/dialog.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/thread.h>
#include <pad.h>
#include <pcb_shape.h>
#include <board_design_settings.h>
#include <netclass.h>
#include <project/net_settings.h>
#include <geometry/eda_angle.h>
#include <string_utils.h>
#include <progress_reporter.h>
#include <reporter.h>
#include <locale_io.h>
#include <advanced_config.h>
#include <geometry/shape_arc.h>


PCB_IO_PADS_BINARY::PCB_IO_PADS_BINARY() :
        PCB_IO( "PADS Binary" )
{
    m_minObjectSize = ADVANCED_CFG::GetCfg().m_PcbImportMinObjectSizeNm;

    LAYER_MAPPABLE_PLUGIN::RegisterCallback(
            std::bind( &PCB_IO_PADS_BINARY::DefaultLayerMappingCallback, this, std::placeholders::_1 ) );
}


PCB_IO_PADS_BINARY::~PCB_IO_PADS_BINARY() = default;


const IO_BASE::IO_FILE_DESC PCB_IO_PADS_BINARY::GetBoardFileDesc() const
{
    IO_FILE_DESC desc;
    desc.m_FileExtensions.emplace_back( "pcb" );
    desc.m_Description = "PADS Binary";
    return desc;
}


const IO_BASE::IO_FILE_DESC PCB_IO_PADS_BINARY::GetLibraryDesc() const
{
    return IO_FILE_DESC( "PADS Binary Library", { "pcb" } );
}


long long PCB_IO_PADS_BINARY::GetLibraryTimestamp( const wxString& aLibraryPath ) const
{
    return 0;
}


bool PCB_IO_PADS_BINARY::CanReadBoard( const wxString& aFileName ) const
{
    if( !PCB_IO::CanReadBoard( aFileName ) )
        return false;

    return PADS_IO::BINARY_PARSER::IsBinaryPadsFile( aFileName );
}


bool PCB_IO_PADS_BINARY::CanReadLibrary( const wxString& aFileName ) const
{
    // The .pcb extension is shared with other tools, so a non-PADS .pcb must not be
    // mis-identified; content-check the magic rather than trusting the extension.
    if( !PCB_IO::CanReadLibrary( aFileName ) )
        return false;

    return PADS_IO::BINARY_PARSER::IsBinaryPadsFile( aFileName );
}


void PCB_IO_PADS_BINARY::loadBoard( const wxString& aFileName, BOARD& aBoard, bool aIsNewLoad,
                                    const std::map<std::string, UTF8>* aProperties, PROJECT* aProject )
{
    LOCALE_IO setlocale;

    if( m_reporter )
        m_reporter->Report( _( "Starting PADS binary PCB import" ), RPT_SEVERITY_INFO );

    if( m_progressReporter )
        m_progressReporter->SetNumPhases( 3 );

    // PADS binary import requester v1.26.  Keep the old behaviour for CLI,
    // automated tests and other callers without a graphical application.
    m_importPadsTeardropMetadata = true;
    m_generatePadsTeardropCopper = true;
    m_importPadsRomansimFont = true;

    if( wxTheApp && wxIsMainThread() )
    {
        if( wxWindow* parent = wxTheApp->GetTopWindow() )
        {
            wxDialog dialog( parent, wxID_ANY, _( "PADS Binary Import Options" ),
                             wxDefaultPosition, wxDefaultSize,
                             wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER );
            wxBoxSizer* mainSizer = new wxBoxSizer( wxVERTICAL );
            wxStaticText* description = new wxStaticText(
                    &dialog, wxID_ANY,
                    _( "Choose how PADS teardrop information is imported." ) );
            wxCheckBox* metadata = new wxCheckBox(
                    &dialog, wxID_ANY, _( "Preserve PADS teardrop metadata on tracks" ) );
            wxCheckBox* copper = new wxCheckBox(
                    &dialog, wxID_ANY, _( "Generate teardrop copper during import" ) );
            wxCheckBox* romansim = new wxCheckBox(
                    &dialog, wxID_ANY, _( "Import PADS Romansim font" ) );

            metadata->SetValue( m_importPadsTeardropMetadata );
            copper->SetValue( m_generatePadsTeardropCopper );
            romansim->SetValue( m_importPadsRomansimFont );
            mainSizer->Add( description, 0, wxALL, 12 );
            mainSizer->Add( metadata, 0, wxLEFT | wxRIGHT | wxBOTTOM, 12 );
            mainSizer->Add( copper, 0, wxLEFT | wxRIGHT | wxBOTTOM, 12 );
            mainSizer->Add( romansim, 0, wxLEFT | wxRIGHT | wxBOTTOM, 12 );

            if( wxSizer* buttons = dialog.CreateSeparatedButtonSizer( wxOK | wxCANCEL ) )
                mainSizer->Add( buttons, 0, wxEXPAND | wxALL, 12 );

            dialog.SetSizerAndFit( mainSizer );

            if( dialog.ShowModal() != wxID_OK )
                THROW_IO_CANCELLED();

            m_importPadsTeardropMetadata = metadata->GetValue();
            m_generatePadsTeardropCopper = copper->GetValue();
            m_importPadsRomansimFont = romansim->GetValue();
        }
    }

    PADS_IO::BINARY_PARSER parser;

    try
    {
        parser.Parse( aFileName );
    }
    catch( const std::exception& e )
    {
        THROW_IO_ERROR( wxString::Format( "Error parsing PADS binary file: %s", e.what() ) );
    }

    m_loadBoard = &aBoard;
    m_parser = &parser;
    m_converter = std::make_unique<PADS_PCB_CONVERTER>( m_loadBoard, m_reporter );
    m_testPointIndex = 1;
    m_consumedTestPointTextIndices.clear();
    // Activate the document alternate stroke font before any PADS text is created.
    if( m_importPadsRomansimFont )
        m_converter->PreparePadsRomansimFont();

    try
    {
        if( m_progressReporter )
            m_progressReporter->BeginPhase( 1 );

        loadBoardSetup();

        // Nets are created before the geometry that references them; loadTracksAndVias resolves
        // each track and via net against this table.
        loadNets();

        if( m_progressReporter )
            m_progressReporter->BeginPhase( 2 );

        loadFootprints();

        // Cluster groups reference the footprints loadFootprints just added, so they follow it.
        loadClusterGroups();
        loadBoardOutline();
        loadGraphicLines();
        loadTracksAndVias();

        std::vector<PADS_IO::TEXT> remainingTexts;
        const std::vector<PADS_IO::TEXT>& allTexts = m_parser->GetTexts();
        remainingTexts.reserve( allTexts.size() - m_consumedTestPointTextIndices.size() );

        for( size_t i = 0; i < allTexts.size(); ++i )
        {
            if( !m_consumedTestPointTextIndices.count( i ) )
                remainingTexts.push_back( allTexts[i] );
        }

        m_converter->LoadTexts( remainingTexts );
        loadCopperShapes();
        loadZones();
        m_converter->LoadKeepouts( m_parser->GetKeepouts() );
        m_converter->LoadDimensions( m_parser->GetDimensions() );

        // Appending merges into a board that already has its own rule file, so nothing would
        // ever load rules written beside the PADS source
        if( aIsNewLoad )
            m_converter->WriteDiffPairRules( aFileName, m_parser->GetDiffPairs() );

        // PADS test-point ratsnest connectivity.
        // Synthetic TP pads already carry the electrical PADS net via SetNet();
        // the attached text is graphical only and must never be used to infer it.
        // Rebuild once after all imported copper/footprints are present so newly
        // created TESTPOINT pads participate immediately in KiCad connectivity.
        if( !m_loadBoard->BuildConnectivity( nullptr ) && m_reporter )
        {
            m_reporter->Report(
                    _( "Failed to rebuild connectivity after importing PADS test points." ),
                    RPT_SEVERITY_WARNING );
        }

        m_converter->ReportStatistics();
    }
    catch( ... )
    {
        clearLoadingState();
        throw;
    }

    clearLoadingState();
}


void PCB_IO_PADS_BINARY::loadBoardSetup()
{
    std::vector<PADS_IO::LAYER_INFO> padsLayerInfos = m_parser->GetLayerInfos();

    // Binary layer records often carry no function code, so the layer name is the only
    // remaining clue to what the layer is for.
    m_converter->SetupLayers( padsLayerInfos, m_parser->GetParameters().layer_count, m_layer_mapping_handler, true );

    // Binary files always use BASIC units, and the stackup thicknesses are BASIC too, so the
    // units have to be settled before anything is scaled.
    m_converter->UnitConverter().SetBasicUnitsMode( true );
    m_converter->SetScaleFactor( PADS_UNIT_CONVERTER::BASIC_TO_NM );

    m_converter->BuildStackup( padsLayerInfos );

    const PADS_IO::POINT& origin = m_parser->GetParameters().origin;

    m_converter->SetOrigin( origin.x, origin.y );

    // Fall back to the board-outline center only when there is no DFT origin; the DFT origin
    // gives exact coordinates and overriding it would shift all parts.
    if( origin.x == 0.0 && origin.y == 0.0 )
        m_converter->SetOriginFromOutlines( m_parser->GetBoardOutlines() );
}


void PCB_IO_PADS_BINARY::loadNets()
{
    const auto& nets = m_parser->GetNets();

    for( const auto& padsNet : nets )
        m_converter->EnsureNet( padsNet.name );

    // Key on the decoded text so buildPad() can match against the reference it already built.
    // ToStdString() would re-encode through the locale, which LOCALE_IO has pinned to "C"
    for( const auto& padsNet : nets )
    {
        for( const PADS_IO::NET_PIN& pin : padsNet.pins )
        {
            wxString key = PADS_COMMON::ConvertText( pin.ref_des ) + wxT( "." )
                           + PADS_COMMON::ConvertText( pin.pin_name );
            m_pinToNetMap[key] = padsNet.name;
        }
    }

    // One KiCad NETCLASS per PADS net class, with its member nets. Empty on boards with no
    // net classes (such as the v0x2021 dialect), where this is a no-op.
    const std::vector<PADS_IO::BIN_NET_CLASS_DEF>& netClasses = m_parser->GetNetClasses();
    const std::vector<PADS_IO::DIFF_PAIR_DEF>& diffPairs = m_parser->GetDiffPairs();

    if( netClasses.empty() && diffPairs.empty() )
        return;

    std::shared_ptr<NET_SETTINGS> netSettings = m_loadBoard->GetDesignSettings().m_NetSettings;

    // Without this flag BOARD::SetProject drops the imported net classes
    m_loadBoard->m_LegacyNetclassesLoaded = true;

    for( const PADS_IO::BIN_NET_CLASS_DEF& nc : netClasses )
    {
        if( nc.name.empty() || nc.nets.empty() )
            continue;

        wxString className = PADS_COMMON::ConvertText( nc.name );

        if( !netSettings->HasNetclass( className ) )
        {
            std::shared_ptr<NETCLASS> kicadClass = std::make_shared<NETCLASS>( className );

            // KiCad's netclass carries one clearance and one track width; the PADS min/max
            // values are advisory and dropped.
            if( nc.hasRuleValues )
            {
                if( nc.clearance > 0 )
                    kicadClass->SetClearance( scaleSize( nc.clearance ) );

                if( nc.trackWidth > 0 )
                    kicadClass->SetTrackWidth( scaleSize( nc.trackWidth ) );
            }

            netSettings->SetNetclass( className, kicadClass );
        }

        // Label assignments are rebuilt from schematic labels on every connectivity pass, so a
        // board-side membership has to be a pattern assignment to survive
        for( const std::string& netname : nc.nets )
        {
            wxString kicadNetname = PADS_COMMON::ConvertInvertedNetName( netname );
            wxString literalNetnamePattern = EscapeString( kicadNetname, CTX_REGEX );
            netSettings->SetNetclassPatternAssignment( literalNetnamePattern, className );
        }
    }

    // Each differential pair becomes one DiffPair_<name> net class.
    for( const PADS_IO::DIFF_PAIR_DEF& dp : diffPairs )
    {
        if( dp.name.empty() )
            continue;

        wxString dpClassName = wxString::Format( wxT( "DiffPair_%s" ), PADS_COMMON::ConvertText( dp.name ) );
        std::shared_ptr<NETCLASS> dpNetclass = std::make_shared<NETCLASS>( dpClassName );

        if( dp.gap > 0 )
            dpNetclass->SetDiffPairGap( scaleSize( dp.gap ) );

        if( dp.width > 0 )
        {
            dpNetclass->SetDiffPairWidth( scaleSize( dp.width ) );
            dpNetclass->SetTrackWidth( scaleSize( dp.width ) );
        }

        netSettings->SetNetclass( dpClassName, dpNetclass );

        if( !dp.positive_net.empty() )
            netSettings->SetNetclassPatternAssignment( PADS_COMMON::ConvertInvertedNetName( dp.positive_net ),
                                                       dpClassName );

        if( !dp.negative_net.empty() )
            netSettings->SetNetclassPatternAssignment( PADS_COMMON::ConvertInvertedNetName( dp.negative_net ),
                                                       dpClassName );
    }
}


void PCB_IO_PADS_BINARY::loadFootprints()
{
    const auto& decals = m_parser->GetPartDecals();
    const auto& parts = m_parser->GetParts();

    for( const auto& padsPart : parts )
    {
        FOOTPRINT* footprint = new FOOTPRINT( m_loadBoard );
        footprint->SetReference( PADS_COMMON::ConvertText( padsPart.name ) );

        KIID symbolUuid = PADS_COMMON::GenerateDeterministicUuid( padsPart.name );
        KIID_PATH path;
        path.push_back( symbolUuid );
        footprint->SetPath( path );

        std::string decalName = padsPart.decal;

        LIB_ID fpid;

        if( !decalName.empty() )
            fpid.SetLibItemName( PADS_COMMON::ConvertText( decalName ) );
        else
            fpid.SetLibItemName( PADS_COMMON::ConvertText( padsPart.name ) );

        footprint->SetFPID( fpid );

        // A part referencing a *PARTTYPE alias (often a manufacturer part number) shows that
        // alias as its value, not the physical decal it resolves to; see linkPartsToDecals().
        footprint->SetValue( PADS_COMMON::ConvertText( padsPart.value.empty() ? padsPart.decal
                                                                              : padsPart.value ) );

        footprint->SetPosition( scalePoint( padsPart.location.x, padsPart.location.y ) );
        footprint->SetOrientation( EDA_ANGLE( padsPart.rotation, DEGREES_T ) );
        footprint->SetLayer( F_Cu );
        footprint->Reference().SetLayer( F_Fab );
        footprint->Reference().SetVisible( false );
        footprint->Value().SetLayer( F_Fab );
        footprint->Value().SetVisible( false );

        auto decalIt = decals.find( decalName );

        if( decalIt == decals.end() )
        {
            if( m_reporter )
            {
                m_reporter->Report( wxString::Format( _( "Part '%s': decal '%s' not found, no pads created" ),
                                                      padsPart.name, decalName ),
                                    RPT_SEVERITY_WARNING );
            }
        }

        if( decalIt != decals.end() )
        {
            const PADS_IO::PART_DECAL& decal = decalIt->second;
            EDA_ANGLE                  partOrient( padsPart.rotation, DEGREES_T );

            for( size_t termIdx = 0; termIdx < decal.terminals.size(); ++termIdx )
                buildPad( footprint, decal, termIdx, partOrient );


            // PADS binary direct-import test v1: instantiate ordinary PARTDECAL drafting
            // directly in the placed footprint. The parser keeps exact major-arc sweeps;
            // start/mid/end avoids the center/start/end minor-vs-major ambiguity in KiCad.
            for( const PADS_IO::DECAL_ITEM& item : decal.items )
            {
                if( item.points.empty() )
                    continue;

                // PADS binary direct-import test v2: footprint keepouts become KiCad
                // footprint rule areas. P/R/C/V map directly; T/A are reported because
                // KiCad has no equivalent footprint rule-area restrictions.
                if( item.type == "KPTCLS" || item.type == "KPTCIR" )
                {
                    bool blockFootprints = item.restrictions.find( 'P' ) != std::string::npos;
                    bool blockTracks = item.restrictions.find( 'R' ) != std::string::npos;
                    bool blockCopper = item.restrictions.find( 'C' ) != std::string::npos;
                    bool blockVias = item.restrictions.find( 'V' ) != std::string::npos;
                    bool unsupportedTestpoint = item.restrictions.find( 'T' ) != std::string::npos;
                    bool unsupportedAccordion = item.restrictions.find( 'A' ) != std::string::npos;

                    if( !blockFootprints && !blockTracks && !blockCopper && !blockVias )
                    {
                        if( m_reporter )
                        {
                            m_reporter->Report(
                                    _( "Skipping PADS footprint keepout with no KiCad-enforceable restrictions" ),
                                    RPT_SEVERITY_WARNING );
                        }

                        continue;
                    }

                    LSET keepoutLayers;

                    if( item.layer == 0 )
                        keepoutLayers = LSET::AllCuMask();
                    else if( item.layer == 1 )
                        keepoutLayers = LSET( { F_Cu } );
                    else if( item.layer == -1 )
                        keepoutLayers = LSET( { B_Cu } );
                    else
                    {
                        if( m_reporter )
                        {
                            m_reporter->Report(
                                    wxString::Format( _( "Skipping PADS footprint keepout on unsupported side %d" ),
                                                      item.layer ),
                                    RPT_SEVERITY_WARNING );
                        }

                        continue;
                    }

                    SHAPE_LINE_CHAIN outline;

                    // PADS binary direct-import test v2.1: ZONEs owned by a FOOTPRINT
                    // store their outline in the footprint's local/library frame.  The
                    // footprint transform applies placement translation/rotation/flip later.
                    // The PARTDECAL vertices are already decal-local, so do not apply
                    // partOrient or footprint->GetPosition() here.
                    auto appendLocalPoint = [&]( double aX, double aY )
                    {
                        outline.Append( VECTOR2I( scaleSize( aX ), -scaleSize( aY ) ) );
                    };

                    if( item.type == "KPTCIR" )
                    {
                        if( item.points.size() != 2 )
                        {
                            if( m_reporter )
                            {
                                m_reporter->Report( _( "Skipping malformed PADS circular footprint keepout" ),
                                                    RPT_SEVERITY_WARNING );
                            }

                            continue;
                        }

                        constexpr int CIRCLE_SEGMENTS = 64;
                        double x1 = item.points[0].x;
                        double y1 = item.points[0].y;
                        double x2 = item.points[1].x;
                        double y2 = item.points[1].y;
                        double cx = ( x1 + x2 ) / 2.0;
                        double cy = ( y1 + y2 ) / 2.0;
                        double dx = x1 - cx;
                        double dy = y1 - cy;
                        double radius = std::hypot( dx, dy );

                        if( radius <= 0.0 )
                            continue;

                        double firstAngle = std::atan2( dy, dx );

                        for( int segment = 0; segment < CIRCLE_SEGMENTS; ++segment )
                        {
                            double angle = firstAngle + 2.0 * M_PI * static_cast<double>( segment )
                                                        / static_cast<double>( CIRCLE_SEGMENTS );
                            appendLocalPoint( cx + radius * std::cos( angle ), cy + radius * std::sin( angle ) );
                        }
                    }
                    else
                    {
                        if( item.points.size() < 3 )
                            continue;

                        size_t pointCount = item.points.size();

                        if( pointCount > 1 && item.points.front().x == item.points.back().x
                            && item.points.front().y == item.points.back().y )
                        {
                            --pointCount;
                        }

                        for( size_t pointIndex = 0; pointIndex < pointCount; ++pointIndex )
                            appendLocalPoint( item.points[pointIndex].x, item.points[pointIndex].y );
                    }

                    if( outline.PointCount() < 3 )
                        continue;

                    outline.SetClosed( true );

                    ZONE* zone = new ZONE( footprint );
                    zone->SetIsRuleArea( true );
                    zone->SetLayerSet( keepoutLayers );
                    zone->SetDoNotAllowFootprints( blockFootprints );
                    zone->SetDoNotAllowTracks( blockTracks );
                    zone->SetDoNotAllowZoneFills( blockCopper );
                    zone->SetDoNotAllowVias( blockVias );
                    zone->Outline()->AddOutline( outline );
                    footprint->Add( zone );

                    if( ( unsupportedTestpoint || unsupportedAccordion ) && m_reporter )
                    {
                        wxString unsupported;

                        if( unsupportedTestpoint )
                            unsupported += wxT( "T" );
                        if( unsupportedAccordion )
                            unsupported += wxT( "A" );

                        m_reporter->Report(
                                wxString::Format(
                                        _( "PADS footprint keepout contains unsupported restriction(s) %s; P/R/C/V were preserved" ),
                                        unsupported ),
                                RPT_SEVERITY_WARNING );
                    }

                    continue;
                }

                PCB_LAYER_ID shapeLayer = F_SilkS;

                if( item.layer != 0 )
                {
                    PCB_LAYER_ID mappedLayer = getMappedLayer( item.layer );

                    if( IsCopperLayer( mappedLayer ) )
                        shapeLayer = mappedLayer == B_Cu ? B_SilkS : F_SilkS;
                    else
                        shapeLayer = mappedLayer;
                }

                if( shapeLayer == UNDEFINED_LAYER )
                {
                    if( m_reporter )
                    {
                        m_reporter->Report( wxString::Format( _( "Skipping decal item on unmapped layer %d" ),
                                                              item.layer ),
                                            RPT_SEVERITY_WARNING );
                    }

                    continue;
                }

                int strokeWidth = std::max( scaleSize( item.width ), m_minObjectSize );
                bool isCircle = item.type == "CIRCLE";
                bool isClosed = item.type == "CLOSED" || isCircle;

                if( isCircle && item.points.size() >= 2 )
                {
                    double x1 = item.points[0].x;
                    double y1 = item.points[0].y;
                    double x2 = item.points[1].x;
                    double y2 = item.points[1].y;
                    double cx = ( x1 + x2 ) / 2.0;
                    double cy = ( y1 + y2 ) / 2.0;
                    double radius = std::hypot( x2 - x1, y2 - y1 ) / 2.0;

                    VECTOR2I center( scaleSize( cx ), -scaleSize( cy ) );
                    VECTOR2I edge( center.x + std::max( scaleSize( radius ), m_minObjectSize ), center.y );
                    RotatePoint( center, partOrient );
                    RotatePoint( edge, partOrient );

                    PCB_SHAPE* shape = new PCB_SHAPE( footprint, SHAPE_T::CIRCLE );
                    shape->SetLayer( shapeLayer );
                    shape->SetCenter( footprint->GetPosition() + center );
                    shape->SetEnd( footprint->GetPosition() + edge );
                    shape->SetStroke( STROKE_PARAMS( strokeWidth, LINE_STYLE::SOLID ) );
                    footprint->Add( shape );
                    continue;
                }

                if( item.points.size() < 2 )
                    continue;

                auto addSegment = [&]( const PADS_IO::ARC_POINT& aStart, const PADS_IO::ARC_POINT& aEnd )
                {
                    PCB_SHAPE* shape = new PCB_SHAPE( footprint );
                    shape->SetLayer( shapeLayer );
                    shape->SetStroke( STROKE_PARAMS( strokeWidth, LINE_STYLE::SOLID ) );
                    VECTOR2I fpPos = footprint->GetPosition();

                    if( aEnd.is_arc )
                    {
                        double midAngle = ( aEnd.arc.start_angle + aEnd.arc.delta_angle / 2.0 ) * M_PI / 180.0;
                        double midX = aEnd.arc.cx + aEnd.arc.radius * std::cos( midAngle );
                        double midY = aEnd.arc.cy + aEnd.arc.radius * std::sin( midAngle );

                        VECTOR2I start( scaleSize( aStart.x ), -scaleSize( aStart.y ) );
                        VECTOR2I mid( scaleSize( midX ), -scaleSize( midY ) );
                        VECTOR2I end( scaleSize( aEnd.x ), -scaleSize( aEnd.y ) );
                        RotatePoint( start, partOrient );
                        RotatePoint( mid, partOrient );
                        RotatePoint( end, partOrient );

                        shape->SetShape( SHAPE_T::ARC );
                        shape->SetArcGeometry( fpPos + start, fpPos + mid, fpPos + end );
                    }
                    else
                    {
                        VECTOR2I start( scaleSize( aStart.x ), -scaleSize( aStart.y ) );
                        VECTOR2I end( scaleSize( aEnd.x ), -scaleSize( aEnd.y ) );
                        RotatePoint( start, partOrient );
                        RotatePoint( end, partOrient );

                        shape->SetShape( SHAPE_T::SEGMENT );
                        shape->SetStart( fpPos + start );
                        shape->SetEnd( fpPos + end );
                    }

                    footprint->Add( shape );
                };

                for( size_t index = 0; index + 1 < item.points.size(); ++index )
                    addSegment( item.points[index], item.points[index + 1] );

                if( isClosed && item.points.size() > 2 )
                {
                    const PADS_IO::ARC_POINT& last = item.points.back();
                    const PADS_IO::ARC_POINT& first = item.points.front();

                    if( last.x != first.x || last.y != first.y )
                        addSegment( last, first );
                }
            }
        }

        // PADS binary direct-import test v2.6: decal defaults plus PART overrides.
        //
        // PADS stores the normal field presentation on the PARTDECAL and only needs
        // a per-placement field when that instance overrides it. Build the effective
        // field set from the decal defaults, then replace by name with PART fields.
        // This also preserves an explicit PART "Show None" override.
        std::vector<PADS_IO::ATTRIBUTE> effectiveFields;

        if( decalIt != decals.end() )
            effectiveFields = decalIt->second.attributes;

        for( const PADS_IO::ATTRIBUTE& partAttribute : padsPart.attributes )
        {
            bool replaced = false;

            for( PADS_IO::ATTRIBUTE& effective : effectiveFields )
            {
                if( effective.name == partAttribute.name )
                {
                    effective = partAttribute;
                    replaced = true;
                    break;
                }
            }

            if( !replaced )
                effectiveFields.push_back( partAttribute );
        }

        std::vector<std::pair<PCB_FIELD*, PADS_IO::ATTRIBUTE>> bboxFields;

        for( const PADS_IO::ATTRIBUTE& attribute : effectiveFields )
        {
            PCB_FIELD* field = nullptr;

            if( attribute.name == "Ref.Des." )
            {
                field = &footprint->Reference();
                field->SetLayer( F_SilkS );
            }
            else if( attribute.name == "Part Type" )
            {
                field = &footprint->Value();
                field->SetLayer( F_Fab );
            }

            if( !field )
                continue;

            KIFONT::FONT* padsRomansim = m_converter->GetPadsRomansimFont();
            int scaledSize = scaleSize( attribute.height );

            if( padsRomansim )
            {
                field->SetTextSize( VECTOR2I( scaledSize, scaledSize ) );
            }
            else
            {
                int charHeight = static_cast<int>( scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextHeightScale );
                int charWidth = static_cast<int>( scaledSize * ADVANCED_CFG::GetCfg().m_PadsPcbTextWidthScale );
                field->SetTextSize( VECTOR2I( charWidth, charHeight ) );
            }

            if( attribute.width > 0 )
                field->SetTextThickness( scaleSize( attribute.width ) );

            VECTOR2I  offset( scaleSize( attribute.x ), -scaleSize( attribute.y ) );
            EDA_ANGLE partAngle( padsPart.rotation, DEGREES_T );
            RotatePoint( offset, partAngle );

            EDA_ANGLE padsTextAngle( attribute.orientation + padsPart.rotation, DEGREES_T );
            EDA_ANGLE textAngle = padsTextAngle;

            // PADS binary direct-import test v2.9: preserve PADS field anchor.
            // A serialized placement-field bbox gives us enough information to fit
            // font size.  X/Y + justification remain the authoritative text anchor.
            VECTOR2I textShift( 0, 0 );

            if( !padsRomansim && !attribute.has_bbox )
            {
                textShift.x = -ADVANCED_CFG::GetCfg().m_PadsTextAnchorOffsetNm;
                RotatePoint( textShift, textAngle );
            }

            const bool keepUpright =
                    attribute.right_reading == PADS_IO::RIGHT_READING::ANGLED;

            if( keepUpright )
            {
                while( textAngle > ANGLE_90 )
                    textAngle -= ANGLE_180;

                while( textAngle <= -ANGLE_90 )
                    textAngle += ANGLE_180;
            }

            // PADS Romansim v3.6 anchor metric correction.
            if( padsRomansim )
            {
                VECTOR2I metricShift = m_converter->GetPadsRomansimAnchorCorrection(
                        attribute.vjust, scaledSize, field->GetTextThickness(), attribute.mirrored );
                RotatePoint( metricShift, padsTextAngle );
                textShift += metricShift;
            }

            EDA_ANGLE rightReadingDelta = textAngle - padsTextAngle;
            rightReadingDelta.Normalize();

            const bool rightReadingFlipped180 =
                    attribute.right_reading == PADS_IO::RIGHT_READING::ANGLED
                    && ( rightReadingDelta == ANGLE_180 || rightReadingDelta == -ANGLE_180 );

            field->SetPosition( footprint->GetPosition() + offset + textShift );
            field->SetTextAngle( textAngle );

            field->SetKeepUpright( keepUpright );
            field->SetVisible( attribute.visible );

            if( attribute.hjust == "LEFT" )
            {
                field->SetHorizJustify( rightReadingFlipped180
                                                ? GR_TEXT_H_ALIGN_RIGHT
                                                : GR_TEXT_H_ALIGN_LEFT );
            }
            else if( attribute.hjust == "RIGHT" )
            {
                field->SetHorizJustify( rightReadingFlipped180
                                                ? GR_TEXT_H_ALIGN_LEFT
                                                : GR_TEXT_H_ALIGN_RIGHT );
            }
            else
            {
                field->SetHorizJustify( GR_TEXT_H_ALIGN_CENTER );
            }

            // PADS Romansim v3.5.2 field vertical-justify mapping.
            if( padsRomansim )
            {
                if( attribute.vjust == "UP" )
                {
                    field->SetVertJustify( rightReadingFlipped180
                                                   ? GR_TEXT_V_ALIGN_BOTTOM
                                                   : GR_TEXT_V_ALIGN_TOP );
                }
                else if( attribute.vjust == "DOWN" )
                {
                    field->SetVertJustify( rightReadingFlipped180
                                                   ? GR_TEXT_V_ALIGN_TOP
                                                   : GR_TEXT_V_ALIGN_BOTTOM );
                }
                else
                {
                    field->SetVertJustify( GR_TEXT_V_ALIGN_CENTER );
                }
            }
            else
            {
                if( attribute.vjust == "UP" )
                {
                    field->SetVertJustify( rightReadingFlipped180
                                                   ? GR_TEXT_V_ALIGN_TOP
                                                   : GR_TEXT_V_ALIGN_BOTTOM );
                }
                else if( attribute.vjust == "DOWN" )
                {
                    field->SetVertJustify( rightReadingFlipped180
                                                   ? GR_TEXT_V_ALIGN_BOTTOM
                                                   : GR_TEXT_V_ALIGN_TOP );
                }
                else
                {
                    field->SetVertJustify( GR_TEXT_V_ALIGN_CENTER );
                }
            }

            if( !padsRomansim && attribute.has_bbox )
                bboxFields.emplace_back( field, attribute );
        }

        m_loadBoard->Add( footprint );

        if( padsPart.bottom_layer )
        {
            footprint->Flip( footprint->GetPosition(), FLIP_DIRECTION::LEFT_RIGHT );

            for( PAD* pad : footprint->Pads() )
            {
                if( pad->GetAttribute() == PAD_ATTRIB::PTH && pad->Padstack().Mode() == PADSTACK::MODE::NORMAL )
                {
                    pad->SetLayerSet( PAD::PTHMask() | ( pad->GetLayerSet() & LSET( { F_Paste, B_Paste } ) ) );
                }
            }
        }

        // PADS binary direct-import test v2.8: bbox-fit PART fields.
        //
        // PADS serializes the final rendered world AABB of placement fields.
        // Measure the real KiCad PCB_FIELD rendering and solve for the X/Y text
        // size that reproduces that box. At arbitrary angle the world AABB
        // width/height depend on both local text dimensions, so use the same
        // numerical 2x2 Newton step as the free-text v2.5 fitter.
        for( auto& [field, attribute] : bboxFields )
        {
            const double padsWidth = attribute.bbox_max.x - attribute.bbox_min.x;
            const double padsHeight = attribute.bbox_max.y - attribute.bbox_min.y;
            const int    targetWidth = scaleSize( padsWidth );
            const int    targetHeight = scaleSize( padsHeight );

            if( targetWidth <= 0 || targetHeight <= 0 )
                continue;

            for( int pass = 0; pass < 6; ++pass )
            {
                const BOX2I currentBox = field->GetBoundingBox();

                if( currentBox.GetWidth() <= 0 || currentBox.GetHeight() <= 0 )
                    break;

                const double errW = static_cast<double>( currentBox.GetWidth() - targetWidth );
                const double errH = static_cast<double>( currentBox.GetHeight() - targetHeight );
                const double tolerance = 1000.0; // 1 um

                if( std::abs( errW ) <= tolerance && std::abs( errH ) <= tolerance )
                    break;

                const VECTOR2I size = field->GetTextSize();
                const int stepX = std::max( 1000, std::max( 1, size.x / 128 ) );
                const int stepY = std::max( 1000, std::max( 1, size.y / 128 ) );

                field->SetTextSize( VECTOR2I( size.x + stepX, size.y ) );
                const BOX2I boxX = field->GetBoundingBox();

                field->SetTextSize( VECTOR2I( size.x, size.y + stepY ) );
                const BOX2I boxY = field->GetBoundingBox();

                field->SetTextSize( size );

                if( boxX.GetWidth() <= 0 || boxX.GetHeight() <= 0
                    || boxY.GetWidth() <= 0 || boxY.GetHeight() <= 0 )
                {
                    break;
                }

                const double j00 =
                        static_cast<double>( boxX.GetWidth() - currentBox.GetWidth() ) / stepX;
                const double j10 =
                        static_cast<double>( boxX.GetHeight() - currentBox.GetHeight() ) / stepX;
                const double j01 =
                        static_cast<double>( boxY.GetWidth() - currentBox.GetWidth() ) / stepY;
                const double j11 =
                        static_cast<double>( boxY.GetHeight() - currentBox.GetHeight() ) / stepY;
                const double det = j00 * j11 - j01 * j10;

                int newX = size.x;
                int newY = size.y;

                if( std::abs( det ) > 1e-6 )
                {
                    double deltaX = ( -j11 * errW + j01 * errH ) / det;
                    double deltaY = (  j10 * errW - j00 * errH ) / det;

                    const double maxStepX =
                            std::max( 1000.0, static_cast<double>( size.x ) * 0.50 );
                    const double maxStepY =
                            std::max( 1000.0, static_cast<double>( size.y ) * 0.50 );

                    deltaX = std::clamp( deltaX, -maxStepX, maxStepX );
                    deltaY = std::clamp( deltaY, -maxStepY, maxStepY );

                    newX = std::max( 1, KiROUND( static_cast<double>( size.x ) + deltaX ) );
                    newY = std::max( 1, KiROUND( static_cast<double>( size.y ) + deltaY ) );
                }
                else
                {
                    const double scaleW =
                            static_cast<double>( targetWidth ) / currentBox.GetWidth();
                    const double scaleH =
                            static_cast<double>( targetHeight ) / currentBox.GetHeight();
                    const double uniformScale =
                            std::sqrt( std::max( 1e-12, scaleW * scaleH ) );

                    newX = std::max( 1, KiROUND( static_cast<double>( size.x ) * uniformScale ) );
                    newY = std::max( 1, KiROUND( static_cast<double>( size.y ) * uniformScale ) );
                }

                if( std::abs( newX - size.x ) <= 1 && std::abs( newY - size.y ) <= 1 )
                    break;

                field->SetTextSize( VECTOR2I( newX, newY ) );
            }

            // Keep the original PADS X/Y + HJUST/VJUST anchor unchanged.
            // The serialized bbox is used only to fit KiCad text size.
        }

        m_partFootprints.push_back( footprint );
    }
}


void PCB_IO_PADS_BINARY::buildPad( FOOTPRINT* aFootprint, const PADS_IO::PART_DECAL& aDecal, size_t aTermIdx,
                                   const EDA_ANGLE& aPartOrient )
{
    const auto& term = aDecal.terminals[aTermIdx];
    PAD* pad = new PAD( aFootprint );
    aFootprint->Add( pad );

    pad->SetNumber( PADS_COMMON::ConvertText( term.name ) );

    VECTOR2I padPos( scaleSize( term.x ), -scaleSize( term.y ) );
    RotatePoint( padPos, aPartOrient );
    pad->SetPosition( aFootprint->GetPosition() + padPos );

    int pinNum = static_cast<int>( aTermIdx + 1 );
    auto stackIt = aDecal.pad_stacks.find( pinNum );

    if( stackIt == aDecal.pad_stacks.end() )
        stackIt = aDecal.pad_stacks.find( 0 );

    if( stackIt != aDecal.pad_stacks.end() && !stackIt->second.empty() )
    {
        const std::vector<PADS_IO::PAD_STACK_LAYER>& stack = stackIt->second;
        const PADS_IO::PAD_STACK_LAYER& layerDef = stack[0];

        std::set<int> serializedLayers;
        bool          ambiguousLayers = false;

        // A relief or anti-pad row repeats the layer ordinal of the copper row it qualifies, so
        // counting it here would read every plane-relief padstack as ambiguous
        for( auto it = std::next( stack.begin() ); it != stack.end(); ++it )
        {
            if( PADS_IO::IsCopperPadRow( *it ) )
                ambiguousLayers |= !serializedLayers.insert( it->layer ).second;
        }

        bool modernZeroDefaultSmd = m_parser->GetVersion() == 0x2024 && layerDef.drill == 0 && layerDef.sizeA <= 0;
        bool legacyZeroDefaultSmd = m_parser->GetVersion() == 0x2022 && layerDef.drill == 0 && layerDef.sizeA <= 0;
        bool zeroDefaultSmd = modernZeroDefaultSmd || legacyZeroDefaultSmd;
        bool hasExplicitLayers = stack.size() > 1 && ( layerDef.drill > 0 || zeroDefaultSmd ) && !ambiguousLayers;
        LSET layerSet;

        if( hasExplicitLayers )
        {
            pad->Padstack().SetMode( PADSTACK::MODE::FRONT_INNER_BACK );
            bool appliedExplicitLayer = false;
            const PADS_IO::PAD_STACK_LAYER* inheritedLegacyShape = nullptr;

            if( legacyZeroDefaultSmd )
            {
                auto inherited = std::find_if( stack.begin(), stack.end(),
                                               []( const PADS_IO::PAD_STACK_LAYER& aLayer )
                                               {
                                                   return aLayer.layer == 0 && aLayer.sizeA > 0;
                                               } );

                if( inherited != stack.end() )
                    inheritedLegacyShape = &*inherited;
            }

            for( const PADS_IO::PAD_STACK_LAYER& stackLayer : stack )
            {
                if( stackLayer.sizeA <= 0 )
                    continue;

                // RT/ST are plane thermal-relief spoke patterns and RA/SA are anti-pad clearances. Neither
                // is pad copper, so they must not reach the shape below.  KiCad derives the relief geometry
                // from the zone, so an RT/ST row only says that this pad connects through spokes rather
                // than solid copper.
                if( PADS_IO::IsThermalReliefPadRow( stackLayer ) )
                {
                    // Note that neither the Kicad GUI nor the PADS importer currently supports these being
                    // different on different layers.

                    pad->Padstack().ForEachUniqueLayer(
                            [&]( PCB_LAYER_ID layer )
                            {
                                pad->Padstack().ZoneConnection( layer ) = ZONE_CONNECTION::THERMAL;
                            } );

                    // TODO: the ASCII PADS importer also handles the spoke width, thermal gap, and spoke
                    // angle here....

                    continue;
                }

                if( PADS_IO::IsAntiPadRow( stackLayer ) )
                    continue;

                if( modernZeroDefaultSmd && stackLayer.layer == 0 )
                    continue;

                if( legacyZeroDefaultSmd && stackLayer.layer <= 0 )
                    continue;

                PCB_LAYER_ID kicadLayer = UNDEFINED_LAYER;

                if( modernZeroDefaultSmd && stackLayer.layer == -1 )
                {
                    kicadLayer = B_Paste;
                    layerSet.set( B_Paste );
                }
                else if( stackLayer.layer == -2 )
                {
                    kicadLayer = F_Cu;
                    layerSet.set( F_Cu );
                }
                else if( stackLayer.layer == -1 )
                {
                    kicadLayer = B_Cu;
                    layerSet.set( B_Cu );
                }
                else if( stackLayer.layer == 0 )
                {
                    if( m_loadBoard->GetCopperLayerCount() > 2 )
                    {
                        kicadLayer = In1_Cu;

                        for( int layer = 2; layer < m_parser->GetParameters().layer_count; ++layer )
                        {
                            PCB_LAYER_ID inner = getMappedLayer( layer );

                            if( IsCopperLayer( inner ) )
                                layerSet.set( inner );
                        }
                    }
                }
                else
                {
                    int          padsLayer = stackLayer.layer;
                    PCB_LAYER_ID mappedLayer = getMappedLayer( padsLayer );

                    // Pad-stack technical rows describe mask/paste presence and
                    // opening size.  They are not copper shapes.  Applying their
                    // geometry through PAD::SetShape()/SetSize() aliases the
                    // FRONT/INNER/BACK padstack slot and can overwrite F.Cu
                    // (observed on PowerPCB 4 DIP/SIP pads).
                    if( mappedLayer == F_Mask || mappedLayer == B_Mask
                        || mappedLayer == F_Paste || mappedLayer == B_Paste )
                    {
                        layerSet.set( mappedLayer );
                        continue;
                    }

                    if( !IsCopperLayer( mappedLayer ) )
                        continue;

                    kicadLayer = mappedLayer;
                    layerSet.set( kicadLayer );
                }

                if( kicadLayer != UNDEFINED_LAYER )
                {
                    PADS_IO::PAD_STACK_LAYER appliedLayer = stackLayer;

                    if( modernZeroDefaultSmd )
                    {
                        appliedLayer.sizeA *= 1.5;
                        appliedLayer.sizeB *= 1.5;
                        appliedLayer.corner_radius *= 1.5;
                    }
                    else if( inheritedLegacyShape )
                    {
                        appliedLayer.shape = inheritedLegacyShape->shape;
                        appliedLayer.sizeA = inheritedLegacyShape->sizeA * 1.5;
                        appliedLayer.sizeB = inheritedLegacyShape->sizeB * 1.5;
                    }

                    applyPadShape( pad, appliedLayer, kicadLayer );
                    appliedExplicitLayer = true;

                    if( zeroDefaultSmd && appliedLayer.shape == "R" )
                        pad->SetRoundRectRadiusRatio( kicadLayer, 0.25 );
                }
            }

            if( zeroDefaultSmd && !appliedExplicitLayer )
            {
                applyPadShape( pad, layerDef, F_Cu );
                applyPadShape( pad, layerDef, F_Mask );
                applyPadShape( pad, layerDef, F_Paste );
                layerSet = LSET( { F_Cu, F_Mask, F_Paste } );
            }
        }
        else
        {
            applyPadShape( pad, layerDef, F_Cu );
        }

        pad->SetOrientation( aPartOrient + EDA_ANGLE( layerDef.rotation, DEGREES_T ) );

        int drill = scaleSize( layerDef.drill );

        if( layerDef.slot_length > 0 && layerDef.slot_length != layerDef.drill )
        {
            pad->SetDrillShape( PAD_DRILL_SHAPE::OBLONG );

            int    drillMajor = scaleSize( layerDef.slot_length );
            double relativeAngle = std::fmod( layerDef.slot_orientation - layerDef.rotation, 360.0 );

            if( relativeAngle < 0 )
                relativeAngle += 360.0;

            bool vertical = ( relativeAngle > 45.0 && relativeAngle < 135.0 )
                            || ( relativeAngle > 225.0 && relativeAngle < 315.0 );
            pad->SetDrillSize( vertical ? VECTOR2I( drill, drillMajor ) : VECTOR2I( drillMajor, drill ) );
        }
        else
        {
            pad->SetDrillSize( VECTOR2I( drill, drill ) );
        }

        if( drill == 0 )
        {
            pad->SetAttribute( PAD_ATTRIB::SMD );

            if( hasExplicitLayers )
            {
                if( !zeroDefaultSmd )
                {
                    if( layerSet.test( F_Cu ) )
                        layerSet |= LSET( { F_Mask, F_Paste } );

                    if( layerSet.test( B_Cu ) )
                        layerSet |= LSET( { B_Mask, B_Paste } );
                }

                pad->SetLayerSet( layerSet );
            }
            else
            {
                pad->SetLayerSet( LSET( { F_Cu, F_Mask, F_Paste } ) );
            }
        }
        else
        {
            // Keep whatever mask and paste rows the stack carried, the way the ASCII path does.
            // If parsePadStacks() supplied explicit copper-layer rows, buildPad() has already
            // populated a FRONT_INNER_BACK padstack above.  Do not collapse it back to NORMAL
            // here: legacy PADS boards can use different front/back shapes (for example a
            // square top and round bottom through-hole pad), and losing that distinction also
            // changes whether a PADS Default teardrop is valid on the back side.
            LSET maskPasteBits = layerSet & LSET( { F_Mask, B_Mask, F_Paste, B_Paste } );

            if( !hasExplicitLayers )
            {
                pad->Padstack().SetMode( PADSTACK::MODE::NORMAL );
                applyPadShape( pad, layerDef, F_Cu );
            }

            if( layerDef.plated )
            {
                pad->SetAttribute( PAD_ATTRIB::PTH );
                pad->SetLayerSet( PAD::PTHMask() | maskPasteBits );
            }
            else
            {
                pad->SetAttribute( PAD_ATTRIB::NPTH );
                pad->SetNumber( wxString() );
                pad->SetLayerSet( PAD::UnplatedHoleMask() | maskPasteBits );
            }
        }
    }
    else
    {
        // 38100 basic units = 1 mil; default 60 mil pad.
        int defaultPad = scaleSize( 60.0 * PADS_IO::SDB_BASIC_PER_MIL );
        pad->SetSize( F_Cu, VECTOR2I( defaultPad, defaultPad ) );
        pad->SetShape( F_Cu, PAD_SHAPE::CIRCLE );
        pad->SetAttribute( PAD_ATTRIB::PTH );
        pad->SetLayerSet( PAD::PTHMask() );
    }

    // An unplated hole is mechanical; joining it to a net pulls ratsnest to a mounting hole
    if( pad->GetAttribute() == PAD_ATTRIB::NPTH )
        return;

    auto netIt = m_pinToNetMap.find( aFootprint->GetReference() + wxT( "." )
                                     + PADS_COMMON::ConvertText( term.name ) );

    if( netIt != m_pinToNetMap.end() )
    {
        NETINFO_ITEM* net = m_loadBoard->FindNet( PADS_COMMON::ConvertInvertedNetName( netIt->second ) );

        if( net )
            pad->SetNet( net );
    }
}


void PCB_IO_PADS_BINARY::applyPadShape( PAD* aPad, const PADS_IO::PAD_STACK_LAYER& aLayer,
                                        PCB_LAYER_ID aKiCadLayer )
{
    auto scaledPadSize = [&]( double aValue )
    {
        return std::max( m_minObjectSize, scaleSize( aValue ) );
    };

    VECTOR2I size( scaledPadSize( aLayer.sizeA ), scaledPadSize( aLayer.sizeA ) );

    auto applyCornerRadius = [&]( const VECTOR2I& aSize, bool aDefaultRound )
    {
        if( aLayer.corner_radius > 0 )
        {
            int    radius = scaledPadSize( aLayer.corner_radius );
            int    minimumDimension = std::min( aSize.x, aSize.y );
            double ratio = minimumDimension > 0
                                   ? std::min( static_cast<double>( radius ) / minimumDimension, 0.5 )
                                   : 0.25;

            aPad->SetShape( aKiCadLayer, PAD_SHAPE::ROUNDRECT );
            aPad->SetRoundRectRadiusRatio( aKiCadLayer, ratio );
        }
        else if( aDefaultRound )
        {
            aPad->SetShape( aKiCadLayer, PAD_SHAPE::ROUNDRECT );
            aPad->SetRoundRectRadiusRatio( aKiCadLayer, 0.25 );
        }
    };

    aPad->SetShape( aKiCadLayer, PADS_PCB::PadsShapeToKiCad( aLayer.shape ) );

    if( aLayer.shape == "O" || aLayer.shape == "OF" )
    {
        VECTOR2I ovalSize( scaledPadSize( aLayer.sizeB ), scaledPadSize( aLayer.sizeA ) );
        aPad->SetSize( aKiCadLayer, ovalSize );
    }
    else if( aLayer.shape == "RF" )
    {
        VECTOR2I rectSize( scaledPadSize( aLayer.sizeB ), scaledPadSize( aLayer.sizeA ) );
        aPad->SetSize( aKiCadLayer, rectSize );
        applyCornerRadius( rectSize, false );

        if( aLayer.finger_offset != 0 )
        {
            int offset = scaleSize( aLayer.finger_offset );
            VECTOR2I padOffset( offset, 0 );
            RotatePoint( padOffset, EDA_ANGLE( aLayer.rotation, DEGREES_T ) );
            aPad->SetOffset( aKiCadLayer, padOffset );
        }
    }
    else if( aLayer.shape == "RC" || aLayer.shape == "OC" )
    {
        VECTOR2I rrSize( scaledPadSize( aLayer.sizeB ), scaledPadSize( aLayer.sizeA ) );
        aPad->SetSize( aKiCadLayer, rrSize );
        applyCornerRadius( rrSize, true );
    }
    else
    {
        aPad->SetSize( aKiCadLayer, size );

        if( aLayer.shape == "S" || aLayer.shape == "ST" )
            applyCornerRadius( size, false );
    }
}


void PCB_IO_PADS_BINARY::loadClusterGroups()
{
    const std::vector<PADS_IO::PART_CLUSTER>& clusters = m_parser->GetClusters();

    if( clusters.empty() )
        return;

    // One PCB_GROUP per cluster, keyed by the 1-based CLSTID the membership field references.
    std::map<int, PCB_GROUP*> clusterGroups;

    for( const PADS_IO::PART_CLUSTER& cluster : clusters )
    {
        PCB_GROUP* group = new PCB_GROUP( m_loadBoard );
        group->SetName( PADS_COMMON::ConvertText( cluster.name ) );
        m_loadBoard->Add( group );
        clusterGroups[cluster.id] = group;
    }

    // m_partFootprints is indexed by part index, so the part-index-keyed membership map
    // resolves directly to a footprint.
    const std::map<size_t, int>& partClusterIds = m_parser->GetPartClusterIds();

    for( size_t i = 0; i < m_partFootprints.size(); ++i )
    {
        auto idIt = partClusterIds.find( i );

        if( idIt == partClusterIds.end() || idIt->second <= 0 )
            continue;

        auto groupIt = clusterGroups.find( idIt->second );

        if( groupIt != clusterGroups.end() )
            groupIt->second->AddItem( m_partFootprints[i] );
    }
}


void PCB_IO_PADS_BINARY::setBoardOutlineArc( PCB_SHAPE* aShape, const PADS_IO::ARC_POINT& aPrev,
                                             const PADS_IO::ARC_POINT& aCurr )
{
    aShape->SetShape( SHAPE_T::ARC );

    // A start/end/center triple is ambiguous (minor vs major arc) for shallow arcs, so
    // sample a midpoint at the sweep midpoint and pass start/mid/end; scaleCoord applies the
    // Y-axis flip uniformly.
    double midAngle = ( aCurr.arc.start_angle + aCurr.arc.delta_angle / 2.0 ) * M_PI / 180.0;
    double midX = aCurr.arc.cx + aCurr.arc.radius * std::cos( midAngle );
    double midY = aCurr.arc.cy + aCurr.arc.radius * std::sin( midAngle );

    VECTOR2I start = scalePoint( aPrev.x, aPrev.y );
    VECTOR2I mid = scalePoint( midX, midY );
    VECTOR2I end = scalePoint( aCurr.x, aCurr.y );

    aShape->SetArcGeometry( start, mid, end );
}


void PCB_IO_PADS_BINARY::loadBoardOutline()
{
    for( const PADS_IO::POLYLINE& polyline : m_parser->GetBoardOutlines() )
    {
        const auto& pts = polyline.points;

        if( pts.size() < 2 )
            continue;

        for( size_t i = 0; i < pts.size() - 1; ++i )
        {
            const PADS_IO::ARC_POINT& p1 = pts[i];
            const PADS_IO::ARC_POINT& p2 = pts[i + 1];

            if( std::abs( p1.x - p2.x ) < 0.001 && std::abs( p1.y - p2.y ) < 0.001 )
                continue;

            PCB_SHAPE* shape = new PCB_SHAPE( m_loadBoard );

            if( p2.is_arc )
            {
                setBoardOutlineArc( shape, p1, p2 );
            }
            else
            {
                shape->SetShape( SHAPE_T::SEGMENT );
                shape->SetStart( scalePoint( p1.x, p1.y ) );
                shape->SetEnd( scalePoint( p2.x, p2.y ) );
            }

            shape->SetWidth( scaleSize( polyline.width ) );
            shape->SetLayer( Edge_Cuts );
            m_loadBoard->Add( shape );
        }

        if( polyline.closed && pts.size() > 2 )
        {
            const PADS_IO::ARC_POINT& pLast = pts.back();
            const PADS_IO::ARC_POINT& pFirst = pts.front();

            bool needsClosing = ( std::abs( pLast.x - pFirst.x ) > 0.001 || std::abs( pLast.y - pFirst.y ) > 0.001 );

            if( needsClosing )
            {
                PCB_SHAPE* shape = new PCB_SHAPE( m_loadBoard );

                if( pFirst.is_arc )
                {
                    setBoardOutlineArc( shape, pLast, pFirst );
                }
                else
                {
                    shape->SetShape( SHAPE_T::SEGMENT );
                    shape->SetStart( scalePoint( pLast.x, pLast.y ) );
                    shape->SetEnd( scalePoint( pFirst.x, pFirst.y ) );
                }

                shape->SetWidth( scaleSize( polyline.width ) );
                shape->SetLayer( Edge_Cuts );
                m_loadBoard->Add( shape );
            }
        }
    }
}


void PCB_IO_PADS_BINARY::loadGraphicLines()
{
    for( const PADS_IO::GRAPHIC_LINE& graphic : m_parser->GetGraphicLines() )
    {
        PCB_LAYER_ID layer = getMappedLayer( graphic.layer );

        if( layer == UNDEFINED_LAYER )
            continue;

        const std::vector<PADS_IO::ARC_POINT>& points = graphic.points;

        if( points.size() == 1 && points[0].is_arc && std::abs( points[0].arc.delta_angle - 360.0 ) < 0.1 )
        {
            PCB_SHAPE* shape = new PCB_SHAPE( m_loadBoard );
            VECTOR2I   center = scalePoint( points[0].arc.cx, points[0].arc.cy );
            int        radius = std::max( scaleSize( points[0].arc.radius ), m_minObjectSize );
            shape->SetShape( SHAPE_T::CIRCLE );
            shape->SetCenter( center );
            shape->SetEnd( VECTOR2I( center.x + radius, center.y ) );
            shape->SetWidth( scaleSize( graphic.width ) );
            shape->SetLayer( layer );
            m_loadBoard->Add( shape );
            continue;
        }

        if( points.size() < 2 )
            continue;

        for( size_t index = 1; index < points.size(); ++index )
        {
            const PADS_IO::ARC_POINT& previous = points[index - 1];
            const PADS_IO::ARC_POINT& current = points[index];

            if( std::abs( previous.x - current.x ) < 0.001 && std::abs( previous.y - current.y ) < 0.001 )
                continue;

            PCB_SHAPE* shape = new PCB_SHAPE( m_loadBoard );

            if( current.is_arc )
            {
                setBoardOutlineArc( shape, previous, current );
            }
            else
            {
                shape->SetShape( SHAPE_T::SEGMENT );
                shape->SetStart( scalePoint( previous.x, previous.y ) );
                shape->SetEnd( scalePoint( current.x, current.y ) );
            }

            shape->SetWidth( scaleSize( graphic.width ) );
            shape->SetLayer( layer );
            m_loadBoard->Add( shape );
        }
    }
}


void PCB_IO_PADS_BINARY::loadTracksAndVias()
{
    const auto& routes = m_parser->GetRoutes();
    const std::vector<PADS_IO::TEXT>& texts = m_parser->GetTexts();
    std::set<wxString> componentRefs;

    for( const PADS_IO::PART& part : m_parser->GetParts() )
        componentRefs.insert( PADS_COMMON::ConvertText( part.name ) );

    for( const auto& route : routes )
    {
        NETINFO_ITEM* net = nullptr;

        if( !route.net_name.empty() )
        {
            net = m_loadBoard->FindNet( PADS_COMMON::ConvertInvertedNetName( route.net_name ) );

            if( !net )
            {
                if( m_reporter )
                {
                    m_reporter->Report(
                            wxString::Format( _( "Route net '%s' not found, skipping" ),
                                              route.net_name ),
                            RPT_SEVERITY_WARNING );
                }

                continue;
            }
        }

        for( const auto& track_def : route.tracks )
        {
            if( track_def.points.size() < 2 )
                continue;

            PCB_LAYER_ID track_layer = getMappedLayer( track_def.layer );

            if( !IsCopperLayer( track_layer ) )
            {
                if( m_reporter )
                {
                    m_reporter->Report(
                            wxString::Format(
                                    _( "Skipped a route on non-copper or unmapped PADS layer %d." ),
                                    track_def.layer ),
                            RPT_SEVERITY_WARNING );
                }

                continue;
            }

            int track_width = scaleSize( track_def.width );

            if( track_width <= 0 )
            {
                if( m_reporter )
                {
                    m_reporter->Report(
                            wxString::Format(
                                    _( "Skipped a non-positive-width route on PADS layer %d." ),
                                    track_def.layer ),
                            RPT_SEVERITY_WARNING );
                }

                continue;
            }

            for( size_t i = 0; i < track_def.points.size() - 1; ++i )
            {
                const PADS_IO::ARC_POINT& p1 = track_def.points[i];
                const PADS_IO::ARC_POINT& p2 = track_def.points[i + 1];

                VECTOR2I startPoint = scalePoint( p1.x, p1.y );
                VECTOR2I endPoint = scalePoint( p2.x, p2.y );

                constexpr int MIN_ROUTE_LENGTH = 500;
                int64_t deltaX = static_cast<int64_t>( endPoint.x ) - startPoint.x;
                int64_t deltaY = static_cast<int64_t>( endPoint.y ) - startPoint.y;

                if( deltaX * deltaX + deltaY * deltaY
                    < MIN_ROUTE_LENGTH * MIN_ROUTE_LENGTH )
                {
                    continue;
                }

                if( p2.is_arc )
                {
                    VECTOR2I center = scalePoint( p2.arc.cx, p2.arc.cy );
                    bool clockwise = p2.arc.delta_angle < 0;

                    SHAPE_ARC shapeArc;
                    shapeArc.ConstructFromStartEndCenter(
                            startPoint, endPoint, center, clockwise, track_width );

                    PCB_ARC* arc = new PCB_ARC( m_loadBoard, &shapeArc );

                    if( net )
                        arc->SetNet( net );

                    arc->SetWidth( track_width );
                    arc->SetLayer( track_layer );
                    m_loadBoard->Add( arc );
                }
                else
                {
                    PCB_TRACK* track = new PCB_TRACK( m_loadBoard );

                    if( net )
                        track->SetNet( net );

                    track->SetWidth( track_width );
                    track->SetLayer( track_layer );
                    track->SetStart( startPoint );
                    track->SetEnd( endPoint );
                    m_loadBoard->Add( track );
                }
            }
        }

        for( const auto& viaDef : route.vias )
        {
            VECTOR2I viaPos = scalePoint( viaDef.location.x, viaDef.location.y );

            if( viaDef.name == "TP" )
            {
                bool hasTopPad = false;
                bool hasBottomPad = false;
                int tpSize = m_minObjectSize;

                for( const PADS_IO::PAD_STACK_LAYER& stackLayer : viaDef.stack )
                {
                    if( stackLayer.sizeA <= 0.0
                        || !PADS_IO::IsCopperPadRow( stackLayer ) )
                    {
                        continue;
                    }

                    tpSize = std::max( tpSize, scaleSize( stackLayer.sizeA ) );

                    if( stackLayer.layer == PADS_LAYER_MAPPER::LAYER_PAD_STACK_TOP )
                        hasTopPad = true;
                    else if( stackLayer.layer == PADS_LAYER_MAPPER::LAYER_PAD_STACK_BOTTOM )
                        hasBottomPad = true;
                }

                PCB_LAYER_ID tpLayer =
                        hasBottomPad && !hasTopPad ? B_Cu : F_Cu;

                FOOTPRINT* footprint = new FOOTPRINT( m_loadBoard );
                footprint->SetReference(
                        wxString::Format( wxT( "TP%d" ), m_testPointIndex++ ) );
                footprint->SetValue( PADS_COMMON::ConvertText( viaDef.name ) );
                footprint->SetPosition( viaPos );
                footprint->SetLayer( tpLayer );

                PAD* pad = new PAD( footprint );
                pad->SetPadstackMode( PADSTACK::MODE::NORMAL );
                pad->SetNumber( wxT( "1" ) );
                pad->SetPosition( viaPos );
                pad->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::CIRCLE );
                pad->SetSize( PADSTACK::ALL_LAYERS,
                              VECTOR2I( tpSize, tpSize ) );
                pad->SetAttribute( PAD_ATTRIB::SMD );
                pad->SetLayerSet(
                        tpLayer == B_Cu ? LSET( { B_Cu } ) : LSET( { F_Cu } ) );

                if( net )
                    pad->SetNet( net );

                footprint->Add( pad );
                m_converter->ConfigureSyntheticTestPoint(
                        footprint, pad, tpSize, tpLayer );

                const PCB_LAYER_ID silkLayer =
                        tpLayer == B_Cu ? B_SilkS : F_SilkS;

                std::optional<size_t> textIndex =
                        m_converter->FindNearbyTestPointText(
                                texts, componentRefs,
                                m_consumedTestPointTextIndices,
                                viaPos, silkLayer );

                if( textIndex )
                {
                    m_converter->AddAttachedTestPointText(
                            footprint, texts[*textIndex] );
                    m_consumedTestPointTextIndices.insert( *textIndex );
                }

                m_loadBoard->Add( footprint );
                continue;
            }

            std::unique_ptr<PCB_VIA> via =
                    std::make_unique<PCB_VIA>( m_loadBoard );

            if( net )
                via->SetNet( net );

            via->SetPosition( viaPos );

            if( viaDef.stack.empty() )
            {
                if( m_reporter )
                {
                    m_reporter->Report(
                            wxString::Format(
                                    _( "Skipped a PADS via on net '%s' with an empty padstack." ),
                                    PADS_COMMON::ConvertText( route.net_name ) ),
                            RPT_SEVERITY_WARNING );
                }

                continue;
            }

            const double viaDrill = viaDef.stack.front().drill;
            via->Padstack().SetMode( PADSTACK::MODE::FRONT_INNER_BACK );

            for( const PADS_IO::PAD_STACK_LAYER& stackLayer : viaDef.stack )
            {
                if( stackLayer.sizeA <= 0
                    || !PADS_IO::IsCopperPadRow( stackLayer ) )
                {
                    continue;
                }

                int width = scaleSize( stackLayer.sizeA );

                if( stackLayer.layer == -2 )
                    via->SetWidth( F_Cu, width );
                else if( stackLayer.layer == 0 )
                    via->SetWidth( PADSTACK::INNER_LAYERS, width );
                else if( stackLayer.layer == -1 )
                    via->SetWidth( B_Cu, width );
            }

            via->SetDrill( scaleSize( viaDrill ) );

            PCB_LAYER_ID startLayer = getMappedLayer( viaDef.start_layer );
            PCB_LAYER_ID endLayer = getMappedLayer( viaDef.end_layer );

            if( !IsCopperLayer( startLayer )
                || !IsCopperLayer( endLayer )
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

            if( ( startLayer == F_Cu && endLayer == B_Cu )
                || ( startLayer == B_Cu && endLayer == F_Cu ) )
            {
                via->SetViaType( VIATYPE::THROUGH );
            }
            else if( std::abs( viaDef.start_layer - viaDef.end_layer ) == 1
                     && ( startLayer == F_Cu || startLayer == B_Cu
                          || endLayer == F_Cu || endLayer == B_Cu ) )
            {
                via->SetViaType( VIATYPE::MICROVIA );
            }
            else if( startLayer == F_Cu || startLayer == B_Cu
                     || endLayer == F_Cu || endLayer == B_Cu )
            {
                via->SetViaType( VIATYPE::BLIND );
            }
            else
            {
                via->SetViaType( VIATYPE::BURIED );
            }

            via->SetLayerPair( startLayer, endLayer );
            m_loadBoard->Add( via.release() );
        }
    }

    // Binary hybrid teardrop conversion v1.12.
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

    for( const PADS_IO::ROUTE& route : routes )
    {
        NETINFO_ITEM* net =
                m_loadBoard->FindNet( PADS_COMMON::ConvertInvertedNetName( route.net_name ) );

        if( !net )
            continue;

        for( const PADS_IO::TEARDROP& td : route.teardrops )
        {
            const VECTOR2I anchorPos = scalePoint( td.x, td.y );

            auto collectConnection =
                    [&]( bool aPrevious )
                    {
                        if( !( aPrevious ? td.previous_connected : td.next_connected ) )
                        {
                            ++tdUnmatched;
                            return;
                        }

                        PCB_LAYER_ID layer =
                                getMappedLayer( aPrevious ? td.previous_layer : td.next_layer );

                        if( !IsCopperLayer( layer ) )
                        {
                            ++tdUnmatched;
                            return;
                        }

                        const auto& neighbour = aPrevious ? td.previous_point : td.next_point;
                        VECTOR2I outside = scalePoint( neighbour.x, neighbour.y );
                        PCB_TRACK* source = nullptr;

                        for( PCB_TRACK* item : m_loadBoard->Tracks() )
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

                        if( m_importPadsTeardropMetadata )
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

                        if( !m_generatePadsTeardropCopper )
                            return;

                        BOARD_ITEM* anchor = nullptr;
                        bool persistentAnchor = false;
                        bool trackNodeAnchor = false;
                        int anchorSize = 0;

                        for( FOOTPRINT* fp : m_loadBoard->Footprints() )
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
                            for( PCB_TRACK* item : m_loadBoard->Tracks() )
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
                            for( PCB_TRACK* item : m_loadBoard->Tracks() )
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

        for( PCB_TRACK* item : m_loadBoard->Tracks() )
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
    TEARDROP_MANAGER nativeTeardrops( m_loadBoard, nullptr );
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
            ZONE ordinaryZone( m_loadBoard );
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
        m_loadBoard->Add( generated.release() );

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


void PCB_IO_PADS_BINARY::loadCopperShapes()
{
    const auto& copperShapes = m_parser->GetCopperShapes();

    // PADS COPPER items are static copper, whereas POUROUT items are generated pours.
    // A generated pour must yield to static copper regardless of its own PADS priority.
    // KiCad resolves overlaps in the opposite direction (higher numeric priority wins),
    // so place standalone COPPER zones one level above every imported pour.
    int maxPadsPourPriority = 0;

    for( const PADS_IO::POUR& pour : m_parser->GetPours() )
    {
        if( !pour.is_cutout )
            maxPadsPourPriority = std::max( maxPadsPourPriority, pour.priority );
    }

    int staticCopperPriority = 1;

    for( const PADS_IO::POUR& pour : m_parser->GetPours() )
    {
        if( !pour.is_cutout )
            staticCopperPriority =
                    std::max( staticCopperPriority, maxPadsPourPriority - pour.priority + 2 );
    }

    for( const PADS_IO::COPPER_SHAPE& copper : copperShapes )
    {
        if( !copper.filled || copper.is_cutout || copper.outline.size() < 3 )
            continue;

        PCB_LAYER_ID layer = getMappedLayer( copper.layer );

        if( layer == UNDEFINED_LAYER )
        {
            if( m_reporter )
            {
                m_reporter->Report( wxString::Format( _( "COPPER item on unmapped layer %d" ), copper.layer ),
                                    RPT_SEVERITY_WARNING );
            }

            continue;
        }

        SHAPE_LINE_CHAIN outline;

        for( const PADS_IO::ARC_POINT& pt : copper.outline )
            outline.Append( scalePoint( pt.x, pt.y ) );

        outline.SetClosed( true );

        if( !IsCopperLayer( layer ) )
        {
            PCB_SHAPE* shape = new PCB_SHAPE( m_loadBoard, SHAPE_T::POLY );
            shape->SetLayer( layer );
            shape->SetFilled( true );
            shape->SetPolyShape( SHAPE_POLY_SET( outline ) );
            m_loadBoard->Add( shape );
            continue;
        }

        ZONE* zone = new ZONE( m_loadBoard );
        zone->SetLayer( layer );
        zone->SetIsRuleArea( false );
        zone->SetAssignedPriority( staticCopperPriority );

        if( !copper.net_name.empty() )
        {
            if( NETINFO_ITEM* net = m_loadBoard->FindNet(
                        PADS_COMMON::ConvertInvertedNetName( copper.net_name ) ) )
            {
                zone->SetNet( net );
            }
        }

        zone->Outline()->AddOutline( outline );
        zone->SetBorderDisplayStyle( ZONE_BORDER_DISPLAY_STYLE::DIAGONAL_EDGE, ZONE::GetDefaultHatchPitch(), true );

        // PADS COPPER is fixed copper; display it upon import.
        zone->SetFilledPolysList( layer, *zone->Outline() );
        zone->SetIsFilled( true );
        zone->SetNeedRefill( false );

        m_loadBoard->Add( zone );
    }
}




void PCB_IO_PADS_BINARY::loadZones()
{
    const std::vector<PADS_IO::POUR>& pours = m_parser->GetPours();
    const PADS_IO::PARAMETERS&        params = m_parser->GetParameters();

    auto isValidPoly =
            []( const std::vector<PADS_IO::ARC_POINT>& pts )
            {
                if( pts.size() >= 3 )
                    return true;

                if( pts.size() == 1 && pts[0].is_arc
                    && std::abs( pts[0].arc.delta_angle ) >= 359.0 )
                {
                    return true;
                }

                return false;
            };

    int maxPriority = 0;

    for( const PADS_IO::POUR& pour_def : pours )
    {
        if( pour_def.priority > maxPriority )
            maxPriority = pour_def.priority;
    }

    std::map<std::string, ZONE*> pourZoneMap;
    std::map<std::string, std::string> hatoutToParent;

    // First pass: create editable zones from POUROUT and record HATOUT ownership.
    for( const PADS_IO::POUR& pour_def : pours )
    {
        if( pour_def.style == PADS_IO::POUR_STYLE::HATCHED )
        {
            hatoutToParent[pour_def.name] = pour_def.owner_pour;
            continue;
        }

        if( pour_def.style == PADS_IO::POUR_STYLE::VOIDOUT
            || pour_def.thermal_type != PADS_IO::THERMAL_TYPE::NONE )
        {
            continue;
        }

        if( !isValidPoly( pour_def.points ) )
            continue;

        PCB_LAYER_ID pourLayer = getMappedLayer( pour_def.layer );

        if( pourLayer == UNDEFINED_LAYER )
            continue;

        ZONE* zone = new ZONE( m_loadBoard );
        zone->SetLayer( pourLayer );

        zone->Outline()->NewOutline();
        m_converter->AppendArcPoints( zone->Outline()->Outline( 0 ), pour_def.points );
        zone->SetBorderDisplayStyle( ZONE_BORDER_DISPLAY_STYLE::DIAGONAL_EDGE,
                                     ZONE::GetDefaultHatchPitch(), true );

        m_converter->ApplyPourSettings( zone, pour_def, maxPriority, params );

        pourZoneMap[pour_def.name] = zone;
        m_loadBoard->Add( zone );
    }

    // Second pass: build ONE accumulated cached fill per POUROUT.
    for( const auto& [pourName, zone] : pourZoneMap )
    {
        PCB_LAYER_ID pourLayer = zone->GetLayer();
        SHAPE_POLY_SET fillPoly;
        bool haveFill = false;

        for( const PADS_IO::POUR& hat_def : pours )
        {
            if( hat_def.style != PADS_IO::POUR_STYLE::HATCHED )
                continue;

            if( hat_def.owner_pour != pourName )
                continue;

            if( !isValidPoly( hat_def.points ) )
                continue;

            SHAPE_POLY_SET hatPoly;
            hatPoly.NewOutline();
            m_converter->AppendArcPoints( hatPoly.Outline( 0 ), hat_def.points );

            if( hatPoly.Outline( 0 ).PointCount() >= 3
                && hatPoly.IsPolygonSelfIntersecting( 0 ) )
            {
                hatPoly.Simplify();
            }

            hatPoly.Inflate( scaleSize( hat_def.width ) / 2,
                             CORNER_STRATEGY::ROUND_ALL_CORNERS, ARC_HIGH_DEF );

            if( !haveFill )
            {
                fillPoly.Append( hatPoly );
                haveFill = true;
            }
            else
            {
                fillPoly.BooleanAdd( hatPoly );
            }
        }

        if( !haveFill )
            continue;

        SHAPE_POLY_SET allVoids;

        for( const PADS_IO::POUR& void_def : pours )
        {
            if( void_def.style != PADS_IO::POUR_STYLE::VOIDOUT )
                continue;

            if( !isValidPoly( void_def.points ) )
                continue;

            auto parentIt = hatoutToParent.find( void_def.owner_pour );

            if( parentIt == hatoutToParent.end() )
                continue;

            if( parentIt->second != pourName )
                continue;

            SHAPE_POLY_SET voidPoly;
            voidPoly.NewOutline();
            m_converter->AppendArcPoints( voidPoly.Outline( 0 ), void_def.points );
            voidPoly.Inflate( scaleSize( void_def.width ) / 2,
                              CORNER_STRATEGY::ROUND_ALL_CORNERS, ARC_HIGH_DEF );

            allVoids.Append( voidPoly );
        }

        if( allVoids.OutlineCount() > 0 )
        {
            allVoids.Simplify();
            fillPoly.BooleanSubtract( allVoids );
        }

        fillPoly.Simplify();

        zone->SetFilledPolysList( pourLayer, fillPoly );
        zone->SetIsFilled( true );
    }
}




std::map<wxString, PCB_LAYER_ID>
PCB_IO_PADS_BINARY::DefaultLayerMappingCallback( const std::vector<INPUT_LAYER_DESC>& aInputLayerDescriptionVector )
{
    std::map<wxString, PCB_LAYER_ID> layerMap;

    for( const INPUT_LAYER_DESC& layer : aInputLayerDescriptionVector )
        layerMap[layer.Name] = layer.AutoMapLayer;

    return layerMap;
}


void PCB_IO_PADS_BINARY::clearLoadingState()
{
    m_loadBoard = nullptr;
    m_parser = nullptr;
    m_converter.reset();
    m_pinToNetMap.clear();
    m_partFootprints.clear();
}
