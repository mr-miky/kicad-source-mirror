/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your option)
 * any later version.
 */

#include <cstdlib> // PADS_V15_BUS_TRACE_INCLUDE
#include <cstdio> // PADS_V15_BUS_TRACE_INCLUDE
#include <sch_io/pads/pads_sch_binary_builder.h>


#include <advanced_config.h>
#include <bus_alias.h>
#include <bitmap_base.h>
#include <lib_id.h>
#include <lib_symbol.h>
#include <connection_graph.h>
#include <embedded_files.h>
#include <advanced_config.h>
#include <font/font.h>
#include <font/font_metrics.h>
#include <font/outline_font.h>
#include <font/stroke_font.h>
#include <page_info.h>
#include <pin_type.h>
#include <sch_bus_entry.h>
#include <sch_bitmap.h>
#include <sch_field.h>
#include <sch_junction.h>
#include <sch_label.h>
#include <sch_line.h>
#include <sch_no_connect.h>
#include <sch_pin.h>
#include <sch_screen.h>
#include <sch_shape.h>
#include <sch_sheet.h>
#include <sch_sheet_pin.h>
#include <sch_sheet_path.h>
#include <sch_symbol.h>
#include <sch_text.h>
#include <font/glyph_types.h>
#include <schematic.h>
#include <schematic_settings.h>
#include <io/pads/pads_attribute_mapper.h>
#include <io/pads/pads_common.h>
#include <io/pads/pads_stroke_font.h>
#include <sch_io/ole_image.h>
#include <sch_io/pads/pads_sch_symbol_builder.h>
#include <stroke_params.h>
#include <string_utils.h>
#include <title_block.h>

#include <ki_exception.h>
#include <paths.h>
#include <wildcards_and_files_ext.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <locale>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <tuple>
#include <utility>
#include <wx/buffer.h>
#include <wx/datetime.h>
#include <wx/file.h>
#include <wx/filename.h>
#include <wx/image.h>
#include <wx/log.h>

namespace PADS_SCH_BINARY
{
namespace
{

    // Keep the 22v fixed sizes in every path, even when the optional PADS
    // font is loaded to measure the experimental baseline placement.
    constexpr bool ENABLE_LOCAL_STROKE_AUTOFIT = false;
    thread_local KIFONT::FONT* g_padsStrokeFont = nullptr;


    bool isValidatedPadsStrokeText( const wxString& aText )
    {
        for( wxUniChar c : aText )
        {
            if( c == '\n' || c == '\r' || c == '\t' )
                continue;

            if( c < 0x20 || c > 0xFF )
                return false;
        }

        return true;
    }


    KIFONT::FONT* preparePadsStrokeFont(
            const PADS_SCH_MODEL& aModel,
            std::vector<PARSER_DIAGNOSTIC>& aDiagnostics )
    {
        if( aModel.version != 0x0006
            && aModel.version != 0x0007
            && aModel.version != 0x0009
            && aModel.version != 0x000D )
        {
            return nullptr;
        }

        wxFileName fontPath;

        fontPath.AssignDir( PATHS::GetStockDataPath() );
        fontPath.AppendDir( wxS( "resources" ) );
        fontPath.AppendDir( wxS( "pads" ) );
        fontPath.SetFullName( wxS( "padsfont.fnt" ) );

        if( !fontPath.FileExists() )
        {
            return nullptr;
        }

        wxFile file( fontPath.GetFullPath() );

        if( !file.IsOpened() )
            return nullptr;

        const wxFileOffset length = file.Length();

        if( length <= 0 || length > 4 * 1024 * 1024 )
        {
            aDiagnostics.emplace_back(
                    RPT_SEVERITY_WARNING,
                    aModel.source,
                    wxS( "padsfont.fnt has an invalid size; using KiCad Newstroke" ) );

            return nullptr;
        }

        std::vector<unsigned char> source(
                static_cast<size_t>( length ) );

        const auto bytesRead =
                file.Read( source.data(), source.size() );

        if( bytesRead
            != static_cast<decltype( bytesRead )>(
                    source.size() ) )
        {
            aDiagnostics.emplace_back(
                    RPT_SEVERITY_WARNING,
                    aModel.source,
                    wxS( "padsfont.fnt could not be read completely; using KiCad Newstroke" ) );

            return nullptr;
        }

        std::vector<char> converted;

        if( !PADS_COMMON::ConvertPadsLogicStrokeFont(
                    source,
                    converted ) )
        {
            aDiagnostics.emplace_back(
                    RPT_SEVERITY_WARNING,
                    aModel.source,
                    wxS( "padsfont.fnt was found but is not a recognized "
                         "PADS Logic stroke font; using KiCad Newstroke" ) );

            return nullptr;
        }

        KIFONT::STROKE_FONT* font =
                KIFONT::STROKE_FONT::LoadAlternateFontFromMemory(
                        converted,
                        fontPath.GetFullPath() );

        if( !font )
        {
            aDiagnostics.emplace_back(
                    RPT_SEVERITY_WARNING,
                    aModel.source,
                    wxS( "padsfont.fnt conversion succeeded but the runtime "
                         "stroke font could not be loaded; using KiCad Newstroke" ) );

            return nullptr;
        }

        aDiagnostics.emplace_back(
                RPT_SEVERITY_INFO,
                aModel.source,
                wxS( "Using external padsfont.fnt for PADS Logic stroke metrics" ) );

        return font;
    }


    class PADS_STROKE_FONT_SCOPE
    {
    public:
        explicit PADS_STROKE_FONT_SCOPE( KIFONT::FONT* aFont ) :
                m_previous( g_padsStrokeFont )
        {
            g_padsStrokeFont = aFont;
        }

        ~PADS_STROKE_FONT_SCOPE()
        {
            g_padsStrokeFont = m_previous;
        }

    private:
        KIFONT::FONT* m_previous;
    };


    int toIU( int64_t aHalfMils )
    {
        return schIUScale.MilsToIU( static_cast<double>( aHalfMils ) / 2.0 );
    }


    VECTOR2I localPoint( const SOURCE_POINT& aPoint )
    {
        return { toIU( aPoint.x ), -toIU( aPoint.y ) };
    }


    // A saved schematic keys its library on the LIB_ID, so two placements of one part type that
    // build different symbols have to be told apart. Keyed by part-type name, valued by the
    // distinct symbols seen under it and the unique name each was given.
    using LIBRARY_SYMBOL_VARIANTS = std::map<wxString, std::vector<std::pair<std::unique_ptr<LIB_SYMBOL>, wxString>>>;


    VECTOR2I pagePoint( const SOURCE_POINT& aPoint, int aPageHeight )
    {
        return { toIU( aPoint.x ), aPageHeight - toIU( aPoint.y ) };
    }


    std::unique_ptr<SCH_BITMAP> makeEmbeddedImage( const MODEL_EMBEDDED_IMAGE& aSource, int aPageHeight,
                                                   std::vector<PARSER_DIAGNOSTIC>& aDiagnostics )
    {
        if( aSource.size.x <= 0 || aSource.size.y <= 0 )
        {
            aDiagnostics.emplace_back( RPT_SEVERITY_WARNING, aSource.source,
                                       wxS( "embedded OLE image has a degenerate page box and was skipped" ) );
            return nullptr;
        }

        auto             bitmap = std::make_unique<SCH_BITMAP>( pagePoint( aSource.position, aPageHeight ) );
        REFERENCE_IMAGE& refImage = bitmap->GetReferenceImage();
        bool             decoded = false;
        wxMemoryBuffer   buffer;

        switch( aSource.type )
        {
        case MODEL_EMBEDDED_IMAGE_TYPE::BMP:
            buffer.AppendData( aSource.data.data(), aSource.data.size() );
            {
                wxLogNull noLog;
                decoded = refImage.ReadImageFile( buffer );
            }
            break;

        case MODEL_EMBEDDED_IMAGE_TYPE::DIB:
            if( OleMakeBmpFromDib( aSource.data, buffer ) )
            {
                wxLogNull noLog;
                decoded = refImage.ReadImageFile( buffer );
            }
            break;

        case MODEL_EMBEDDED_IMAGE_TYPE::WMF:
        {
            wxImage image;
            int width = std::clamp<int64_t>( std::abs( static_cast<int64_t>( aSource.extent[2] ) - aSource.extent[0] ),
                                             1, 4096 );
            int height = std::clamp<int64_t>( std::abs( static_cast<int64_t>( aSource.extent[3] ) - aSource.extent[1] ),
                                              1, 4096 );

            if( OleRenderWmf( aSource.data, width, height, image ) )
            {
                // Clamp before rounding; llround on an out-of-range double is undefined
                double scaledHeight = static_cast<double>( width ) * aSource.size.y / aSource.size.x;
                int    fittedHeight =
                        static_cast<int>( std::llround( std::clamp( scaledHeight, 1.0, 4096.0 ) ) );
                image.Rescale( width, fittedHeight, wxIMAGE_QUALITY_HIGH );
                decoded = refImage.SetImage( image );
            }

            break;
        }

        case MODEL_EMBEDDED_IMAGE_TYPE::UNSUPPORTED: break;
        }

        if( !decoded )
        {
            aDiagnostics.emplace_back( RPT_SEVERITY_WARNING, aSource.source,
                                       wxS( "embedded OLE image could not be rasterized and was skipped" ) );
            return nullptr;
        }

        const int targetWidth = toIU( aSource.size.x );
        const int targetHeight = toIU( aSource.size.y );

        if( targetWidth <= 0 || targetHeight <= 0 )
            THROW_IO_ERROR( FormatParserError( aSource.source, wxS( "embedded image has invalid page size" ) ) );

        const wxImage* decodedImage = refImage.GetImage().GetImageData();

        if( decodedImage && decodedImage->IsOk() )
        {
            const int fittedHeight =
                    std::max( 1, static_cast<int>( std::llround( static_cast<double>( decodedImage->GetWidth() )
                                                                 * targetHeight / targetWidth ) ) );

            if( fittedHeight != decodedImage->GetHeight() )
            {
                wxImage fitted = decodedImage->Copy();
                fitted.Rescale( fitted.GetWidth(), fittedHeight, wxIMAGE_QUALITY_HIGH );
                refImage.SetImage( fitted );
            }
        }

        refImage.SetWidth( targetWidth );

        const VECTOR2I center = bitmap->GetPosition();

        if( aSource.mirrorHorizontal )
            bitmap->MirrorHorizontally( center.x );

        if( aSource.mirrorVertical )
            bitmap->MirrorVertically( center.y );

        return bitmap;
    }


    LINE_STYLE lineStyle( MODEL_LINE_STYLE aStyle )
    {
        switch( aStyle )
        {
        case MODEL_LINE_STYLE::DEFAULT:
        case MODEL_LINE_STYLE::SOLID: return LINE_STYLE::SOLID;
        case MODEL_LINE_STYLE::DASH: return LINE_STYLE::DASH;
        case MODEL_LINE_STYLE::DOT: return LINE_STYLE::DOT;
        case MODEL_LINE_STYLE::DASH_DOT: return LINE_STYLE::DASHDOT;
        }

        return LINE_STYLE::SOLID;
    }


    FILL_T fillStyle( MODEL_FILL_STYLE aFill )
    {
        switch( aFill )
        {
        case MODEL_FILL_STYLE::NONE: return FILL_T::NO_FILL;
        case MODEL_FILL_STYLE::FILLED: return FILL_T::FILLED_SHAPE;
        case MODEL_FILL_STYLE::HATCHED: return FILL_T::HATCH;
        }

        return FILL_T::NO_FILL;
    }


    ELECTRICAL_PINTYPE pinType( uint32_t aType )
    {
        switch( aType )
        {
        case 0: return ELECTRICAL_PINTYPE::PT_UNSPECIFIED; // PADS 'U' = Undefined
        case 1: return ELECTRICAL_PINTYPE::PT_INPUT;
        case 2: return ELECTRICAL_PINTYPE::PT_OUTPUT;
        case 3: return ELECTRICAL_PINTYPE::PT_BIDI;
        case 4: return ELECTRICAL_PINTYPE::PT_TRISTATE;
        case 5: return ELECTRICAL_PINTYPE::PT_OPENCOLLECTOR;
        case 6: return ELECTRICAL_PINTYPE::PT_OPENEMITTER;
        case 7: return ELECTRICAL_PINTYPE::PT_POWER_IN;
        default: return ELECTRICAL_PINTYPE::PT_UNSPECIFIED;
        }
    }


    GRAPHIC_PINSHAPE pinShape( uint32_t aStyle )
    {
        switch( aStyle )
        {
        case 1: return GRAPHIC_PINSHAPE::INVERTED;
        case 2: return GRAPHIC_PINSHAPE::CLOCK;
        case 3: return GRAPHIC_PINSHAPE::INVERTED_CLOCK;
        default: return GRAPHIC_PINSHAPE::LINE;
        }
    }


    SOURCE_POINT transformPadsTerminalVector( const SOURCE_POINT& aVector, int aAngle, uint32_t aXym )
    {
        const double radians = static_cast<double>( aAngle ) * M_PI / 1800.0;
        const double c = std::cos( radians );
        const double s = std::sin( radians );

        SOURCE_POINT result = aVector;
        result.x = std::llround( static_cast<double>( aVector.x ) * c
                                 - static_cast<double>( aVector.y ) * s );
        result.y = std::llround( static_cast<double>( aVector.x ) * s
                                 + static_cast<double>( aVector.y ) * c );

        if( aXym & 0x1 )
            result.x = -result.x;

        if( aXym & 0x2 )
            result.y = -result.y;

        return result;
    }


    SOURCE_POINT padsTerminalStemVector( const MODEL_PIN_DEFINITION& aPin )
    {
        if( aPin.pinDecalGeometryResolved )
            return transformPadsTerminalVector( aPin.pinDecalVector, aPin.angle, aPin.xym );

        // Compatibility fallback for malformed/incomplete libraries.  Normal
        // imports use the resolved pin-decal geometry above.
        SOURCE_POINT fallback;

        if( aPin.decalName.text.Contains( wxS( "VRT" ) ) )
            fallback.y = -aPin.length;
        else
            fallback.x = aPin.length;

        return transformPadsTerminalVector( fallback, aPin.angle, aPin.xym );
    }


    PIN_ORIENTATION pinOrientation( const MODEL_PIN_DEFINITION& aPin )
    {
        const SOURCE_POINT stemVector = padsTerminalStemVector( aPin );
        const int64_t      kicadDx = stemVector.x;
        const int64_t      kicadDy = -stemVector.y; // PADS Y-up -> KiCad Y-down

        if( std::abs( kicadDx ) >= std::abs( kicadDy ) )
            return kicadDx >= 0 ? PIN_ORIENTATION::PIN_RIGHT : PIN_ORIENTATION::PIN_LEFT;

        return kicadDy >= 0 ? PIN_ORIENTATION::PIN_DOWN : PIN_ORIENTATION::PIN_UP;
    }


    GR_TEXT_H_ALIGN_T horizontalJustification( MODEL_JUSTIFICATION aJustification )
    {
        switch( aJustification )
        {
        case MODEL_JUSTIFICATION::CENTER: return GR_TEXT_H_ALIGN_CENTER;
        case MODEL_JUSTIFICATION::RIGHT: return GR_TEXT_H_ALIGN_RIGHT;
        default: return GR_TEXT_H_ALIGN_LEFT;
        }
    }


    GR_TEXT_V_ALIGN_T verticalJustification( MODEL_JUSTIFICATION aJustification )
    {
        switch( aJustification )
        {
        case MODEL_JUSTIFICATION::LEFT: return GR_TEXT_V_ALIGN_TOP;
        case MODEL_JUSTIFICATION::RIGHT: return GR_TEXT_V_ALIGN_BOTTOM;
        default: return GR_TEXT_V_ALIGN_CENTER;
        }
    }


    bool hasSystemFace( const MODEL_TEXT_PRESENTATION& aPresentation )
    {
        return !aPresentation.font.text.IsEmpty() && aPresentation.font.text != wxS( "Default Font" );
    }


    struct STROKE_TEXT_GEOMETRY
    {
        VECTOR2D minimum = VECTOR2D( 0, 0 );
        VECTOR2D maximum = VECTOR2D( 0, 0 );
        VECTOR2I advance;
        bool     hasInk = false;
    };


    // Measure ink relative to the raw draw origin, separately from advance.
    // As in the original fitting code, stroke thickness is excluded.
    STROKE_TEXT_GEOMETRY measureStrokeGeometry(
            KIFONT::FONT* aFont,
            const wxString& aText,
            const VECTOR2I& aSize,
            bool aBold,
            bool aItalic )
    {
        STROKE_TEXT_GEOMETRY result;

        if( !aFont || !aFont->IsStroke() )
            return result;

        TEXT_STYLE_FLAGS style = 0;

        if( aBold )
            style |= TEXT_STYLE::BOLD;

        if( aItalic )
            style |= TEXT_STYLE::ITALIC;

        std::vector<std::unique_ptr<KIFONT::GLYPH>> glyphs;

        result.advance = aFont->GetTextAsGlyphs(
                nullptr, &glyphs, aText, aSize,
                VECTOR2I(), ANGLE_0, false,
                VECTOR2I(), style );

        bool initialized = false;
        double minX = 0.0;
        double maxX = 0.0;
        double minY = 0.0;
        double maxY = 0.0;

        for( const auto& glyph : glyphs )
        {
            if( !glyph->IsStroke() )
                continue;

            const auto& stroke =
                    static_cast<const KIFONT::STROKE_GLYPH&>( *glyph );

            for( const auto& polyline : stroke )
            {
                for( const VECTOR2D& point : polyline )
                {
                    if( !initialized )
                    {
                        minX = maxX = point.x;
                        minY = maxY = point.y;
                        initialized = true;
                    }
                    else
                    {
                        minX = std::min( minX, point.x );
                        maxX = std::max( maxX, point.x );
                        minY = std::min( minY, point.y );
                        maxY = std::max( maxY, point.y );
                    }
                }
            }
        }

        result.minimum = VECTOR2D( minX, minY );
        result.maximum = VECTOR2D( maxX, maxY );
        result.hasInk = initialized;
        return result;
    }


    VECTOR2D strokeGlyphExtents( KIFONT::FONT* aFont, const wxString& aText,
                                const VECTOR2I& aSize, bool aBold, bool aItalic )
    {
        const STROKE_TEXT_GEOMETRY geometry = measureStrokeGeometry(
                aFont, aText, aSize, aBold, aItalic );
        return geometry.maximum - geometry.minimum;
    }


    // Fit Newstroke to the actual geometry of the PADS stroke glyphs.
    VECTOR2I fittedStrokeTextSize(
            const wxString& text,
            const MODEL_TEXT_PRESENTATION& aPresentation )
    {
        const VECTOR2I fallback =
                PADS_SCH_BINARY_BUILDER::TextSize( aPresentation );

        const int nativeSize = toIU( aPresentation.height );

        if( !ENABLE_LOCAL_STROKE_AUTOFIT
            || !g_padsStrokeFont
            || hasSystemFace( aPresentation )
            || nativeSize <= 0
            || text.IsEmpty()
            || !isValidatedPadsStrokeText( text )
            || text.Contains( wxS( "${" ) ) )
        {
            return fallback;
        }

        const bool bold = aPresentation.bold;
        const bool italic = aPresentation.italic;

        KIFONT::FONT* newstroke =
                KIFONT::FONT::GetFont( wxEmptyString );

        const VECTOR2I nominal( nativeSize, nativeSize );

        // Raw glyph extraction is restricted to plain single-line text.
        if( text.Contains( wxS( "\n" ) )
            || text.Contains( wxS( "~{" ) )
            || text.Contains( wxS( "^{" ) )
            || text.Contains( wxS( "_{" ) ) )
        {
            return fallback;
        }


        const VECTOR2D target = strokeGlyphExtents(
                g_padsStrokeFont, text, nominal, bold, italic );

        VECTOR2I size = nominal;

        for( int iteration = 0; iteration < 6; ++iteration )
        {
            const VECTOR2D current = strokeGlyphExtents(
                    newstroke, text, size, bold, italic );

            const int nextX =
                    target.x > 0.0 && current.x > 0.0
                    ? KiROUND( double( size.x ) * target.x / current.x )
                    : size.x;

            const int nextY =
                    target.y > 0.0 && current.y > 0.0
                    ? KiROUND( double( size.y ) * target.y / current.y )
                    : size.y;

            const VECTOR2I next( nextX, nextY );

            if( next.x <= 0 || next.y <= 0 )
                return fallback;

            if( next == size )
                break;

            size = next;
        }

        if( target.x <= 0.0 && target.y <= 0.0 )
            return fallback;

        return size;

    }


    void fitNewstrokeToPadsText(
            EDA_TEXT* aText,
            const MODEL_TEXT_PRESENTATION& aPresentation )
    {
        aText->SetFont( KIFONT::FONT::GetFont( wxEmptyString ) );
        aText->SetTextSize(
                fittedStrokeTextSize(
                        aText->GetText(), aPresentation ) );
    }


    void applyTextPresentation(
            EDA_TEXT* aText, const MODEL_TEXT_PRESENTATION& aPresentation, bool aVisible,
            std::vector<PARSER_DIAGNOSTIC>& aDiagnostics )
    {
        const bool usePadsStrokeFont =
                ENABLE_LOCAL_STROKE_AUTOFIT
                && !hasSystemFace( aPresentation )
                && g_padsStrokeFont
                && isValidatedPadsStrokeText( aText->GetText() );

        if( aPresentation.height > 0 )
        {
            VECTOR2I textSize =
                    PADS_SCH_BINARY_BUILDER::TextSize( aPresentation );

            aText->SetTextSize( textSize );
        }

        aText->SetHorizJustify( horizontalJustification( aPresentation.horizontalJustification ) );
        aText->SetVertJustify( verticalJustification( aPresentation.verticalJustification ) );
        aText->SetBold( aPresentation.bold );
        aText->SetItalic( aPresentation.italic );
        aText->SetVisible( aVisible );

        if( aPresentation.width > 0 )
            aText->SetTextThickness( toIU( aPresentation.width ) );


        if( hasSystemFace( aPresentation ) )
        {
            aText->SetFont(
                    KIFONT::FONT::GetFont(
                            aPresentation.font.text,
                            aPresentation.bold,
                            aPresentation.italic ) );
        }
        else if( usePadsStrokeFont
                 && aPresentation.height > 0 )
        {
            fitNewstrokeToPadsText( aText, aPresentation );
        }

        // PADS gives the rendered stroke; run it back through the bold factor once the face is
        // resolved, since only a stroke font applies that factor
        aText->MigrateLegacyBoldStrokeWidth();

        if( aPresentation.underline )
        {
            aDiagnostics.push_back( MakePropertyDiagnostic( RPT_SEVERITY_WARNING, aPresentation.source,
                                                            wxS( "underline" ), PROPERTY_DISPOSITION::UNSUPPORTED,
                                                            wxS( "PADS underline presentation is unsupported" ) ) );
        }
    }


    // Each library orders its off-page decals freely, so the side comes from the decal outline around its origin
    void applyOffpageDirection( SCH_LABEL_BASE* aLabel, const MODEL_LABEL& aSource,
                                const MODEL_SYMBOL_DEFINITION& aDecal )
    {
        if( aDecal.pins.size() == 1 )
        {
            // A decal pin that drives the net marks where the signal enters this sheet
            switch( pinType( aDecal.pins.front().electricalType ) )
            {
            case ELECTRICAL_PINTYPE::PT_OUTPUT: aLabel->SetShape( LABEL_FLAG_SHAPE::L_INPUT ); break;
            case ELECTRICAL_PINTYPE::PT_INPUT: aLabel->SetShape( LABEL_FLAG_SHAPE::L_OUTPUT ); break;
            case ELECTRICAL_PINTYPE::PT_BIDI: aLabel->SetShape( LABEL_FLAG_SHAPE::L_BIDI ); break;
            default: break;
            }
        }

        int64_t minX = std::numeric_limits<int64_t>::max();
        int64_t maxX = std::numeric_limits<int64_t>::min();

        for( const MODEL_GRAPHIC& graphic : aDecal.graphics )
        {
            if( graphic.kind == MODEL_GRAPHIC_KIND::TEXT )
                continue;

            for( const SOURCE_POINT& point : graphic.points )
            {
                minX = std::min( minX, point.x );
                maxX = std::max( maxX, point.x );
            }
        }

        const bool bodyOnLeft = minX < 0 && maxX <= 0;

        if( !bodyOnLeft && !( minX >= 0 && maxX > 0 ) )
            return;

        const int quarterTurns =
                ( NormalizeAngle(
                        aSource.angle
                        + ( bodyOnLeft ? 1800 : 0 ) )
                  + 450 ) / 900 % 4;

        static constexpr std::array<SPIN_STYLE::SPIN, 4> spins = { SPIN_STYLE::RIGHT, SPIN_STYLE::UP,
                                                                    SPIN_STYLE::LEFT, SPIN_STYLE::BOTTOM };

        aLabel->SetSpinStyle( spins[quarterTurns] );


    }


    SPIN_STYLE padsBusEntryLabelSpinStyle( const SOURCE_POINT& aTextOffset )
    {
        if( std::abs( aTextOffset.x ) >= std::abs( aTextOffset.y ) )
            return aTextOffset.x >= 0 ? SPIN_STYLE::RIGHT
                                      : SPIN_STYLE::LEFT;

        return aTextOffset.y >= 0 ? SPIN_STYLE::UP
                                  : SPIN_STYLE::BOTTOM;
    }


    void fitOffpageBodyHeight( SCH_LABEL_BASE* aLabel, const MODEL_LABEL& aSource )
    {
        if( !aLabel || aSource.offpageBodyHeight <= 0 )
            return;

        const int targetBody = toIU( aSource.offpageBodyHeight );
        int       low = 1;
        int       high = targetBody;
        int       best = low;

        while( low <= high )
        {
            const int candidate = low + ( high - low ) / 2;
            aLabel->SetTextSize( VECTOR2I( candidate, candidate ) );

            const BOX2I body = aLabel->GetBodyBoundingBox( nullptr );
            const bool horizontal =
                    aLabel->GetSpinStyle() == SPIN_STYLE::LEFT
                    || aLabel->GetSpinStyle() == SPIN_STYLE::RIGHT;
            const int bodyThickness = horizontal ? body.GetHeight() : body.GetWidth();

            if( bodyThickness <= targetBody )
            {
                best = candidate;
                low = candidate + 1;
            }
            else
            {
                high = candidate - 1;
            }
        }

        aLabel->SetTextSize( VECTOR2I( best, best ) );
    }


    bool isPolarEllipticalArc( const MODEL_GRAPHIC& aGraphic )
    {
        if( ( aGraphic.source.version != 0x000D
              && aGraphic.source.version != 0x0009 )
            || aGraphic.kind != MODEL_GRAPHIC_KIND::ARC )
        {
            return false;
        }

        const auto dx = std::abs( aGraphic.arcBoundsEnd.x
                                  - aGraphic.arcBoundsStart.x );
        const auto dy = std::abs( aGraphic.arcBoundsEnd.y
                                  - aGraphic.arcBoundsStart.y );

        return dx > 0 && dy > 0 && dx != dy;
    }


    std::vector<SOURCE_POINT> ellipticalArcPoints(
            const MODEL_GRAPHIC& aGraphic )
    {
        const double rx = std::abs(
                static_cast<double>( aGraphic.arcBoundsEnd.x )
                - aGraphic.arcBoundsStart.x ) / 2.0;

        const double ry = std::abs(
                static_cast<double>( aGraphic.arcBoundsEnd.y )
                - aGraphic.arcBoundsStart.y ) / 2.0;

        const double cx =
                ( static_cast<double>( aGraphic.arcBoundsStart.x )
                  + aGraphic.arcBoundsEnd.x ) / 2.0;

        const double cy =
                ( static_cast<double>( aGraphic.arcBoundsStart.y )
                  + aGraphic.arcBoundsEnd.y ) / 2.0;

        const double start =
                aGraphic.arcStartAngle * M_PI / 1800.0;

        const double sweep =
                aGraphic.arcSweepAngle * M_PI / 1800.0
                * ( aGraphic.arcClockwise ? -1.0 : 1.0 );

        // Rendering subdivision only, not native PADS quantization.
        const int segments = std::max(
                2, static_cast<int>(
                        std::ceil( std::abs( sweep )
                                   * 180.0 / M_PI ) ) );

        std::vector<SOURCE_POINT> points;
        points.reserve( segments + 1 );
        points.push_back( aGraphic.points.front() );

        for( int i = 1; i < segments; ++i )
        {
            const double theta = start + sweep * i / segments;
            const double c = std::cos( theta );
            const double s = std::sin( theta );
            const double r = 1.0 / std::hypot( c / rx, s / ry );

            SOURCE_POINT point{
                std::llround( cx + r * c ),
                std::llround( cy + r * s ),
                aGraphic.source
            };

            if( point.x != points.back().x
                || point.y != points.back().y )
            {
                points.push_back( point );
            }
        }

        const SOURCE_POINT& end = aGraphic.points.back();

        if( end.x != points.back().x || end.y != points.back().y )
            points.push_back( end );

        return points;
    }


    std::unique_ptr<SCH_SHAPE> makeShape( const MODEL_GRAPHIC& aGraphic, bool aPageCoordinates, int aPageHeight )
    {
        if( aGraphic.kind == MODEL_GRAPHIC_KIND::TEXT || aGraphic.points.size() < 2 )
            THROW_IO_ERROR( FormatParserError( aGraphic.source, wxS( "graphic has inconsistent geometry" ) ) );

        auto convert = [&]( const SOURCE_POINT& aPoint )
        {
            return aPageCoordinates ? pagePoint( aPoint, aPageHeight ) : localPoint( aPoint );
        };

        SHAPE_T shapeType = SHAPE_T::POLY;

        switch( aGraphic.kind )
        {
        case MODEL_GRAPHIC_KIND::RECTANGLE: shapeType = SHAPE_T::RECTANGLE; break;
        case MODEL_GRAPHIC_KIND::CIRCLE: shapeType = SHAPE_T::CIRCLE; break;
        case MODEL_GRAPHIC_KIND::ARC: shapeType = SHAPE_T::ARC; break;
        default: shapeType = SHAPE_T::POLY; break;
        }

        if( isPolarEllipticalArc( aGraphic ) )
            shapeType = SHAPE_T::POLY;

        auto shape = std::make_unique<SCH_SHAPE>( shapeType, aPageCoordinates ? LAYER_NOTES : LAYER_DEVICE );

        if( isPolarEllipticalArc( aGraphic ) )
        {
            for( const SOURCE_POINT& point : ellipticalArcPoints( aGraphic ) )
                shape->AddPoint( convert( point ) );
        }
        else if( aGraphic.kind == MODEL_GRAPHIC_KIND::RECTANGLE && aGraphic.points.size() >= 2 )
        {
            shape->SetStart( convert( aGraphic.points[0] ) );
            shape->SetEnd( convert( aGraphic.points[1] ) );
        }
        else if( aGraphic.kind == MODEL_GRAPHIC_KIND::CIRCLE && aGraphic.points.size() >= 2 )
        {
            if( aGraphic.source.version == 0x0009
                || aGraphic.source.version == 0x000D )
            {
                const SOURCE_POINT& first = aGraphic.points[0];
                const SOURCE_POINT& second = aGraphic.points[1];

                // Preserve fractional half-mils until final IU conversion.
                const double cx =
                        ( static_cast<double>( first.x ) + second.x ) / 2.0;
                const double cy =
                        ( static_cast<double>( first.y ) + second.y ) / 2.0;

                const double radius =
                        std::hypot( static_cast<double>( second.x ) - first.x,
                                    static_cast<double>( second.y ) - first.y )
                        / 2.0;

                const int cxIU = schIUScale.MilsToIU( cx / 2.0 );
                const int cyIU = schIUScale.MilsToIU( cy / 2.0 );
                const int radiusIU = schIUScale.MilsToIU( radius / 2.0 );

                const VECTOR2I center(
                        cxIU,
                        aPageCoordinates ? aPageHeight - cyIU : -cyIU );

                shape->SetStart( center );
                shape->SetEnd( center + VECTOR2I( radiusIU, 0 ) );
            }
            else
            {
                SOURCE_POINT center;
                center.x = ( aGraphic.points[0].x + aGraphic.points[1].x ) / 2;
                center.y = ( aGraphic.points[0].y + aGraphic.points[1].y ) / 2;
                shape->SetStart( convert( center ) );
                shape->SetEnd( convert( aGraphic.points[0] ) );
            }
        }
        else if( aGraphic.kind == MODEL_GRAPHIC_KIND::ARC && aGraphic.points.size() >= 2 )
        {
            const SOURCE_POINT& start = aGraphic.points.front();
            const SOURCE_POINT& end = aGraphic.points.back();
            double              startAngle = std::atan2( static_cast<double>( start.y - aGraphic.arcCenter.y ),
                                                         static_cast<double>( start.x - aGraphic.arcCenter.x ) );
            double              sweep = std::abs( aGraphic.arcSweepAngle ) * M_PI / 1800.0;

            if( aGraphic.arcClockwise )
                sweep = -sweep;

            double       radius = std::hypot( static_cast<double>( start.x - aGraphic.arcCenter.x ),
                                              static_cast<double>( start.y - aGraphic.arcCenter.y ) );
            SOURCE_POINT mid;
            mid.x = aGraphic.arcCenter.x + std::llround( radius * std::cos( startAngle + sweep / 2.0 ) );
            mid.y = aGraphic.arcCenter.y + std::llround( radius * std::sin( startAngle + sweep / 2.0 ) );
            shape->SetArcGeometry( convert( start ), convert( mid ), convert( end ) );
        }
        else
        {
            for( const SOURCE_POINT& point : aGraphic.points )
                shape->AddPoint( convert( point ) );

            shape->NormalizeClosedPolygon();
        }

        shape->SetStroke( STROKE_PARAMS( toIU( aGraphic.strokeWidth ), lineStyle( aGraphic.lineStyle ) ) );
        shape->SetFillMode( fillStyle( aGraphic.fill ) );
        return shape;
    }


    // 23b: offline v0.4 calibration, minus_interchar, best_common_anchor.
    // Plain V6/V7/V9 definition text; horizontal and vertical right-reading.
    // Other local angles retain the existing fallback until validated.
    // Offsets refer to the original justification, in KiCad Y-down space.
    // The PADS vertical metric is still a hypothesis; validate the renderer.
    bool alignLegacyEmbeddedStrokeParametric( SCH_TEXT& aText, const MODEL_GRAPHIC& aGraphic )
    {
        const MODEL_TEXT_PRESENTATION& presentation = aGraphic.presentation;
        const wxString& content = aGraphic.text.text;

        const auto version = aGraphic.source.version;
        const int angle = NormalizeAngle( aGraphic.angle );

        if( ( version != 0x0006 && version != 0x0007 && version != 0x0009 )
            || ( angle != 0 && angle != 900 )
            || hasSystemFace( presentation ) || presentation.height <= 0
            || presentation.underline || presentation.bold || presentation.italic
            || content.IsEmpty()
            || content.Contains( wxS( "${" ) ) || content.Contains( wxS( "~{" ) )
            || content.Contains( wxS( "^{" ) ) || content.Contains( wxS( "_{" ) ) )
        {
            return false;
        }

        bool hasNonSpace = false;

        for( wxUniChar c : content )
        {
            if( c < 0x20 || c > 0x7E )
                return false;

            if( c != 0x20 )
                hasNonSpace = true;
        }

        if( !hasNonSpace )
            return false;

        constexpr double scaleX = 0.581;
        constexpr double scaleY = 0.666;
        constexpr double offsetX = -0.12227631578947365;
        constexpr double offsetY = 0.09025238095238092;

        const int nativeHeight = toIU( presentation.height );
        const VECTOR2I nativeAnchor = aText.GetPosition();
        const VECTOR2I size( std::max( 1, KiROUND( nativeHeight * scaleX ) ),
                             std::max( 1, KiROUND( nativeHeight * scaleY ) ) );
        const VECTOR2I correction( KiROUND( nativeHeight * offsetX ),
                                   KiROUND( nativeHeight * offsetY ) );
        KIFONT::FONT* newstroke = KIFONT::FONT::GetFont( wxEmptyString );

        aText.SetFont( newstroke );
        aText.SetTextSize( size );

        // The fit assumes the original justification, not CENTER/CENTER.
        // Evaluate both KiCad origins with identical size and pen width.
        TEXT_ATTRIBUTES attributes = aText.GetAttributes();
        attributes.m_StrokeWidth = aText.GetEffectiveTextPenWidth();
        const VECTOR2I originalOffset = newstroke->GetAlignedDrawPosition(
                content, VECTOR2I(), attributes, KIFONT::METRICS::Default() );

        aText.SetHorizJustify( GR_TEXT_H_ALIGN_CENTER );
        aText.SetVertJustify( GR_TEXT_V_ALIGN_CENTER );
        attributes = aText.GetAttributes();
        attributes.m_StrokeWidth = aText.GetEffectiveTextPenWidth();
        const VECTOR2I centeredOffset = newstroke->GetAlignedDrawPosition(
                content, VECTOR2I(), attributes, KIFONT::METRICS::Default() );

        // GetAlignedDrawPosition returns an unrotated line offset. Rotate the
        // entire anchor displacement, not just the calibration correction.
        // KiCad Y-down: positive 90 degrees maps (x,y) to (y,-x).
        const VECTOR2I localDisplacement = correction + originalOffset - centeredOffset;
        const VECTOR2I displacement = angle == 900
                ? VECTOR2I( localDisplacement.y, -localDisplacement.x )
                : localDisplacement;
        const VECTOR2I finalAnchor = nativeAnchor + displacement;
        aText.SetPosition( finalAnchor );

        wxLogMessage( wxS( "PADS TEXT PARAMETRIC V%04X angle=%d text=[%s] nativeAnchorIU=%d,%d "
                           "correctionIU=%d,%d originalOffsetIU=%d,%d centeredOffsetIU=%d,%d "
                           "finalAnchorIU=%d,%d sizeIU=%d,%d heightIU=%d penIU=%d justify=%d,%d" ),
                      static_cast<unsigned>( version ), angle, content.c_str(),
                      nativeAnchor.x, nativeAnchor.y, correction.x, correction.y, originalOffset.x, originalOffset.y,
                      centeredOffset.x, centeredOffset.y, finalAnchor.x, finalAnchor.y,
                      size.x, size.y, nativeHeight, attributes.m_StrokeWidth,
                      static_cast<int>( presentation.horizontalJustification ),
                      static_cast<int>( presentation.verticalJustification ) );

        return true;
    }

    std::unique_ptr<SCH_TEXT> makeGraphicText(
            const MODEL_GRAPHIC& aGraphic,
            std::vector<PARSER_DIAGNOSTIC>& aDiagnostics,
            bool aAlignEmbeddedParametric = false )
    {
        if( aGraphic.points.empty() )
            THROW_IO_ERROR( FormatParserError(
                    aGraphic.source,
                    wxS( "symbol text has no position" ) ) );

        auto text = std::make_unique<SCH_TEXT>(
                localPoint( aGraphic.points.front() ),
                aGraphic.text.text,
                LAYER_DEVICE );

        text->SetTextAngle(
                EDA_ANGLE( aGraphic.angle, TENTHS_OF_A_DEGREE_T ) );

        applyTextPresentation(
                text.get(),
                aGraphic.presentation,
                aGraphic.presentation.visible,
                aDiagnostics );

        if( aAlignEmbeddedParametric && alignLegacyEmbeddedStrokeParametric( *text, aGraphic ) )
            return text;

        constexpr bool CENTER_V9_EMBEDDED_TEXT = true;

        if( aGraphic.source.version != 0x0009 || CENTER_V9_EMBEDDED_TEXT )
        {
            // PADS anchors embedded symbol text by a justified point on the
            // rendered text cell.  KiCad keeps library text right-reading as
            // symbol instances rotate, so preserve the rendered position by
            // converting that edge/corner anchor to the geometric text center.
            const BOX2I box = text->GetTextBox( nullptr );

            text->SetPosition(
                    VECTOR2I(
                            box.GetX() + box.GetWidth() / 2,
                            box.GetY() + box.GetHeight() / 2 ) );

            text->SetHorizJustify( GR_TEXT_H_ALIGN_CENTER );
            text->SetVertJustify( GR_TEXT_V_ALIGN_CENTER );
        }

        return text;
    }

    std::unique_ptr<SCH_TEXT> makePageText( const SOURCE_STRING& aText, const SOURCE_POINT& aPosition, int aAngle,
                                            const MODEL_TEXT_PRESENTATION& aPresentation, int aPageHeight,
                                            std::vector<PARSER_DIAGNOSTIC>& aDiagnostics )
    {
        auto text = std::make_unique<SCH_TEXT>( pagePoint( aPosition, aPageHeight ), aText.text, LAYER_NOTES );
        text->SetTextAngle( EDA_ANGLE( aAngle, TENTHS_OF_A_DEGREE_T ) );

        // The s-expression writer emits no visibility for a plain text and the reader forces it
        // visible, so importing hidden would disagree with the first save
        if( !aPresentation.visible )
        {
            aDiagnostics.push_back( MakePropertyDiagnostic( RPT_SEVERITY_WARNING, aPresentation.source,
                                                            wxS( "display_flags" ), PROPERTY_DISPOSITION::UNSUPPORTED,
                                                            wxS( "hidden PADS text is unsupported" ) ) );
        }

        applyTextPresentation( text.get(), aPresentation, true, aDiagnostics );

        if( aPresentation.source.version == 0x0007 )
        {
            const VECTOR2I fallback =
                    PADS_SCH_BINARY_BUILDER::TextSize( aPresentation );

            const VECTOR2I actual = text->GetTextSize();

            wxLogMessage(
                    wxS( "V7 FREETEXT padsfont=%d systemface=%d "
                         "height=%lld width=%lld nominalIU=%d "
                         "fallback=%d,%d actual=%d,%d text=[%s]" ),
                    g_padsStrokeFont != nullptr,
                    hasSystemFace( aPresentation ),
                    static_cast<long long>( aPresentation.height ),
                    static_cast<long long>( aPresentation.width ),
                    toIU( aPresentation.height ),
                    fallback.x, fallback.y,
                    actual.x, actual.y,
                    aText.text );
        }

        return text;
    }


    size_t appendPageGraphic( SCH_SCREEN* aScreen, const MODEL_GRAPHIC& aGraphic, int aPageHeight,
                              std::vector<PARSER_DIAGNOSTIC>& aDiagnostics )
    {
        if( aGraphic.kind == MODEL_GRAPHIC_KIND::TEXT )
        {
            if( aGraphic.points.empty() )
                THROW_IO_ERROR( FormatParserError( aGraphic.source, wxS( "page text has no position" ) ) );

            std::unique_ptr<SCH_TEXT> text = makePageText( aGraphic.text, aGraphic.points.front(), aGraphic.angle,
                                                           aGraphic.presentation, aPageHeight, aDiagnostics );
            aScreen->Append( text.get() );
            text.release();
            return 1;
        }

        if( ( aGraphic.kind == MODEL_GRAPHIC_KIND::LINE || aGraphic.kind == MODEL_GRAPHIC_KIND::POLYLINE )
            && aGraphic.fill == MODEL_FILL_STYLE::NONE )
        {
            if( aGraphic.points.size() < 2 )
                THROW_IO_ERROR(
                        FormatParserError( aGraphic.source, wxS( "page polyline has inconsistent geometry" ) ) );

            for( size_t point = 1; point < aGraphic.points.size(); ++point )
            {
                auto line =
                        std::make_unique<SCH_LINE>( pagePoint( aGraphic.points[point - 1], aPageHeight ), LAYER_NOTES );
                line->SetEndPoint( pagePoint( aGraphic.points[point], aPageHeight ) );
                line->SetStroke( STROKE_PARAMS( toIU( aGraphic.strokeWidth ), lineStyle( aGraphic.lineStyle ) ) );
                aScreen->Append( line.get() );
                line.release();
            }

            return aGraphic.points.size() - 1;
        }

        std::unique_ptr<SCH_SHAPE> shape = makeShape( aGraphic, true, aPageHeight );

        if( aGraphic.fill == MODEL_FILL_STYLE::FILLED )
            shape->SetFilled( true );

        aScreen->Append( shape.get() );
        shape.release();
        return 1;
    }


    std::string padsPowerDecalName( const MODEL_LABEL& aLabel )
    {
        if( !aLabel.decalName.text.IsEmpty() )
            return aLabel.decalName.text.ToStdString();

        return aLabel.text.text.ToStdString();
    }


    std::string padsPowerStyle( const MODEL_LABEL& aLabel )
    {
        return PADS_SCH::PADS_SCH_SYMBOL_BUILDER::GetPowerStyleFromVariant(
                padsPowerDecalName( aLabel ),
                aLabel.kind == MODEL_LABEL_KIND::GROUND ? "G" : "P" );
    }


    bool useNativePowerGeometry( const MODEL_LABEL& aLabel,
                                 const MODEL_SYMBOL_DEFINITION* aDefinition )
    {
        if( !aDefinition )
            return false;

        return aLabel.source.version == 0x0006 || aLabel.source.version == 0x0007
               || ( aLabel.source.version == 0x0009 && aDefinition->HasNativePowerGeometry() );
    }


    // Only one unambiguous, independently visible literal equal to the
    // electrical NET can be represented by the mandatory VALUE field.
    const MODEL_GRAPHIC* matchingNativePowerText( const MODEL_LABEL& aLabel,
                                                 const MODEL_SYMBOL_DEFINITION* aDefinition )
    {
        if( !useNativePowerGeometry( aLabel, aDefinition ) )
            return nullptr;

        const MODEL_GRAPHIC* candidate = nullptr;

        for( const MODEL_GRAPHIC& graphic : aDefinition->graphics )
        {
            if( graphic.kind != MODEL_GRAPHIC_KIND::TEXT )
                continue;

            if( candidate || !graphic.presentation.visible || graphic.points.empty()
                || graphic.presentation.height <= 0 || graphic.text.text.IsEmpty()
                || graphic.text.text != aLabel.text.text )
            {
                return nullptr;
            }

            candidate = &graphic;
        }

        return candidate;
    }


    const MODEL_GRAPHIC* legacyPowerValueText( const MODEL_LABEL& aLabel,
                                              const MODEL_SYMBOL_DEFINITION* aDefinition )
    {
        // A hidden NETNAME does not hide an independently visible CAEDECAL TEXT.
        return aLabel.presentation.visible ? nullptr : matchingNativePowerText( aLabel, aDefinition );
    }


    std::unique_ptr<LIB_SYMBOL> makePadsPowerLibrary(
            const MODEL_LABEL& aLabel,
            const MODEL_SYMBOL_DEFINITION* aDefinition,
            std::vector<PARSER_DIAGNOSTIC>& aDiagnostics )
    {
        wxString name;

        if( aLabel.kind == MODEL_LABEL_KIND::GROUND )
            name = aLabel.symbolVariant == 1   ? wxS( "PADS_GNDA" )
                   : aLabel.symbolVariant == 2 ? wxS( "PADS_GNDCH" )
                                               : wxS( "PADS_GND" );
        else
            name = wxString::Format( wxS( "PADS_POWER_%u" ), aLabel.symbolVariant );

        const std::string style = padsPowerStyle( aLabel );

        if( style.empty() )
            return nullptr;

        PADS_SCH::PARAMETERS params;
        PADS_SCH::PADS_SCH_SYMBOL_BUILDER symbolBuilder( params );
        std::unique_ptr<LIB_SYMBOL> symbol(
                symbolBuilder.BuildKiCadPowerSymbol( style, padsPowerDecalName( aLabel ) ) );

        if( !symbol )
            return nullptr;

        if( useNativePowerGeometry( aLabel, aDefinition ) )
        {
            // Preserve the native PADS power-symbol geometry.
            // Keep the electrical pin and mandatory KiCad fields.
            std::vector<SCH_ITEM*> syntheticGraphics;

            for( SCH_ITEM& item : symbol->GetDrawItems() )
            {
                if( item.Type() == SCH_SHAPE_T
                    || item.Type() == SCH_TEXT_T )
                {
                    syntheticGraphics.push_back( &item );
                }
            }

            for( SCH_ITEM* item : syntheticGraphics )
                symbol->RemoveDrawItem( item );

            const MODEL_GRAPHIC* valueText = legacyPowerValueText( aLabel, aDefinition );
            const bool v9 = aLabel.source.version == 0x0009;
            const MODEL_GRAPHIC* matchingText = v9 ? matchingNativePowerText( aLabel, aDefinition ) : nullptr;
            bool retainedLegacyLiteral = false;

            for( const MODEL_GRAPHIC& graphic :
                 aDefinition->graphics )
            {
                if( graphic.kind == MODEL_GRAPHIC_KIND::TEXT )
                {
                    const wxString& literal = graphic.text.text;
                    const bool previouslySuppressed =
                            literal.CmpNoCase( aLabel.text.text ) == 0
                            || literal.CmpNoCase( aLabel.decalName.text ) == 0;

                    if( &graphic == valueText )
                        continue;

                    // Keep the established V6/V7 behavior. For V9 suppress
                    // only one exact matching literal when NETNAME is visible;
                    // a decal name may differ from its actual electrical NET.
                    if( aLabel.presentation.visible
                        && ( v9 ? &graphic == matchingText : previouslySuppressed ) )
                    {
                        continue;
                    }

                    // V9 has two possible bodies: all native literals retained
                    // or the sole matching literal represented by VALUE.
                    retainedLegacyLiteral |= v9 || previouslySuppressed;

                    auto text =
                            makeGraphicText(
                                    graphic, aDiagnostics );

                    text->SetUnit( 0 );
                    symbol->AddDrawItem( text.release() );
                }
                else
                {
                    auto shape =
                            makeShape( graphic, false, 0 );

                    symbol->AddDrawItem( shape.release() );
                }
            }

            name += wxString::Format(
                    wxS( "_V%u_%u" ),
                    static_cast<unsigned>( aLabel.source.version ),
                    aDefinition->id.Value() );

            // The same native decal can require different static graphics
            // when its electrical NET differs from the original literal.
            if( retainedLegacyLiteral )
                name += wxS( "_STATIC" );
        }

        // Keep the binary import's private library identifier stable.
        symbol->SetName( name );
        return symbol;
    }


    int padsPowerOrientation( const MODEL_LABEL& aLabel )
    {
        // OFFPAGE contains the authored rotation for native power bodies,
        // or the folded orientation for the historical synthetic path.
        // Neither the wire path nor the NETNAMES text is an orientation source.
        switch( NormalizeAngle( aLabel.symbolAngle ) )
        {
        case 0:    return SYM_ORIENT_0;
        case 900:  return SYM_ORIENT_90;
        case 1800: return SYM_ORIENT_180;
        case 2700: return SYM_ORIENT_270;
        default:   return SYM_ORIENT_0;
        }
    }


    std::unique_ptr<SCH_SYMBOL> makePowerSymbol( const MODEL_LABEL& aLabel,
                                                 const MODEL_SYMBOL_DEFINITION* aDefinition,
                                                 const SCH_SHEET_PATH& aPath,
                                                 int aPageHeight, int aOrdinal,
                                                 std::vector<PARSER_DIAGNOSTIC>& aDiagnostics,
                                                 std::optional<VECTOR2I> aGeneratedPosition = std::nullopt )
    {
        // PADS off-page mirror flags require a mutable symbol orientation.
        int orientation = padsPowerOrientation( aLabel );

        std::unique_ptr<LIB_SYMBOL> library =
                makePadsPowerLibrary(
                        aLabel, aDefinition, aDiagnostics );

        if( !library )
            THROW_IO_ERROR( FormatParserError( aLabel.source, wxS( "could not construct power symbol" ) ) );

        // The support sheet uses canonical synthetic decals, not an original
        // OFFPAGE instance. Keep its library IDs separate from native decals.
        if( aGeneratedPosition )
            library->SetName( wxS( "PADS_SIGPIN_" ) + wxString::FromUTF8( padsPowerStyle( aLabel ) ) );

        auto   symbol = std::make_unique<SCH_SYMBOL>();
        LIB_ID libId;
        libId.SetLibNickname( LIB_ID::FixIllegalLibNicknameChars( wxS( "pads_import" ) ) );
        libId.SetLibItemName( LIB_ID::FixIllegalLibItemChars( library->GetName() ) );
        symbol->SetLibId( libId );
        symbol->SetLibSymbol( library.release() );
        symbol->SetExcludedFromBOM( true );
        symbol->SetExcludedFromBoard( true );
        symbol->SetExcludedFromPosFiles( true );
        symbol->SetPosition( aGeneratedPosition.value_or( pagePoint( aLabel.position, aPageHeight ) ) );

        // Native bodies require the full authored OFFPAGE transform.
        // VD and the V9 synthetic fallback retain their folded orientation.
        const bool nativeTransform = aLabel.source.version == 0x0006
                                     || aLabel.source.version == 0x0007
                                     || useNativePowerGeometry( aLabel, aDefinition );

        if( nativeTransform )
        {
            if( aLabel.offpageMirrorFlags & 1 )
                orientation |= SYM_MIRROR_Y;

            if( aLabel.offpageMirrorFlags & 2 )
                orientation |= SYM_MIRROR_X;
        }

        symbol->SetOrientation( orientation );
        const wxString reference = wxString::Format( wxS( "#PWR%04d" ), aOrdinal );
        symbol->SetRef( &aPath, reference );
        symbol->AddHierarchicalReference( aPath.Path(), reference, 1 );
        symbol->SetValueFieldText( aLabel.text.text, &aPath );

        if( SCH_FIELD* field = symbol->GetField( FIELD_T::REFERENCE ) )
            field->SetVisible( false );

        if( SCH_FIELD* value = symbol->GetField( FIELD_T::VALUE ) )
        {
            value->SetText( aLabel.text.text );

            if( aGeneratedPosition )
            {
                // The generated symbol has no native NETNAME presentation.
                // Put its visible value beyond the outward-facing graphic.
                const int size = schIUScale.MilsToIU( 50 );
                value->SetTextSize( VECTOR2I( size, size ) );
                value->SetTextAngle( EDA_ANGLE( 0, DEGREES_T ) );
                const bool down = ( aLabel.kind == MODEL_LABEL_KIND::GROUND )
                                  != ( NormalizeAngle( aLabel.symbolAngle ) == 1800 );
                value->SetEffectiveHorizJustify( GR_TEXT_H_ALIGN_CENTER );
                value->SetEffectiveVertJustify( GR_TEXT_V_ALIGN_CENTER );
                value->SetPosition( *aGeneratedPosition
                                    + VECTOR2I( 0, schIUScale.MilsToIU( down ? 300 : -300 ) ) );
                value->SetVisible( true );
                return symbol;
            }

            if( const MODEL_GRAPHIC* graphic = legacyPowerValueText( aLabel, aDefinition ) )
            {
                // Reuse the embedded-text centering path so mirrored/rotated
                // symbols retain the native text cell's geometric center.
                auto text = makeGraphicText( *graphic, aDiagnostics );
                value->SetPosition( symbol->GetPosition()
                                    + symbol->GetTransform().TransformCoordinate( text->GetPosition() ) );
                value->SetTextAngle( EDA_ANGLE( graphic->angle, TENTHS_OF_A_DEGREE_T ) );
                applyTextPresentation( value, graphic->presentation, true, aDiagnostics );
                value->SetHorizJustify( GR_TEXT_H_ALIGN_CENTER );
                value->SetVertJustify( GR_TEXT_V_ALIGN_CENTER );

                wxLogMessage( wxS( "PWRTRACE V%04X %s NET=[%s] path=EMBEDDED_TEXT visible=1" ),
                              static_cast<unsigned>( aLabel.source.version ), reference,
                              aLabel.text.text );
                return symbol;
            }

            // Temporary POWER presentation diagnostic.
            wxLogMessage(
                    wxS( "PWRTRACE V%04X %s NET=[%s] "
                         "path=%s default=%d visible=%d "
                         "angle=%d mirror=%u "
                         "anchor=%lld,%lld "
                         "offset=%lld,%lld "
                         "defaultOffset=%lld,%lld "
                         "textAngle=%d" ),
                    static_cast<unsigned>( aLabel.source.version ),
                    reference,
                    aLabel.text.text,
                    aLabel.hasNetNamePresentation
                            ? wxS( "NETNAME" )
                            : aLabel.hasDefaultPresentation
                                    ? wxS( "DEFAULT" )
                                    : wxS( "FALLBACK" ),
                    int( aLabel.hasDefaultPresentation ),
                    int( aLabel.presentation.visible ),
                    int( aLabel.symbolAngle ),
                    unsigned( aLabel.offpageMirrorFlags ),
                    static_cast<long long>( aLabel.position.x ),
                    static_cast<long long>( aLabel.position.y ),
                    static_cast<long long>( aLabel.textOffset.x ),
                    static_cast<long long>( aLabel.textOffset.y ),
                    static_cast<long long>( aLabel.defaultTextOffset.x ),
                    static_cast<long long>( aLabel.defaultTextOffset.y ),
                    int( aLabel.textAngle ) );

            if( aLabel.hasNetNamePresentation )
            {
                // NETNAMES A is the authored offset from the electrical
                // anchor. Do not apply the parent transform a second time.
                value->SetPosition( symbol->GetPosition()
                                    + localPoint( aLabel.textOffset ) );
                // NETNAMES stores the authored text angle independently from
                // the OFFPAGE/power-symbol orientation.
                EDA_ANGLE textAngle( aLabel.textAngle, TENTHS_OF_A_DEGREE_T );

                // SCH_FIELD::GetDrawRotation swaps horizontal and vertical
                // text when the parent symbol transform exchanges axes.
                // Preserve the absolute NETNAMES text orientation.
                if( ( nativeTransform || aLabel.source.version == 0x000D )
                    && symbol->GetTransform().y1 )
                {
                    textAngle = textAngle.IsHorizontal()
                                        ? ANGLE_VERTICAL
                                        : ANGLE_HORIZONTAL;
                }

                value->SetTextAngle( textAngle );
                applyTextPresentation( value, aLabel.presentation,
                                       aLabel.presentation.visible, aDiagnostics );

                // NETNAMES justification is expressed in the
                // authored text frame, not the parent symbol frame.
                if( nativeTransform || aLabel.source.version == 0x000D )
                {
                    value->SetEffectiveHorizJustify( value->GetHorizJustify() );
                    value->SetEffectiveVertJustify( value->GetVertJustify() );
                }
            }
            else if( aLabel.hasDefaultPresentation )
            {
                // CAEDECAL REF-DES is local to the power/ground symbol.
                VECTOR2I textOffset =
                        symbol->GetTransform().TransformCoordinate(
                                localPoint( aLabel.defaultTextOffset ) );

                value->SetPosition( symbol->GetPosition() + textOffset );
                value->SetTextAngle(
                        EDA_ANGLE( aLabel.defaultAngle, TENTHS_OF_A_DEGREE_T ) );
                applyTextPresentation( value, aLabel.defaultPresentation,
                                       aLabel.presentation.visible, aDiagnostics );
            }
            else
            {
                applyTextPresentation( value, aLabel.presentation,
                                       aLabel.presentation.visible, aDiagnostics );
            }
        }

        return symbol;
    }


    const wxString PADS_PIN_NUMBER_CALIBRATION =
            wxS( "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-./[]" );
    const wxString PADS_PIN_NAME_CALIBRATION =
            wxS( "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ_#~+-/[]" );


    int fittedPinTextSize( const wxString& aCalibration, const MODEL_TEXT_PRESENTATION& aPresentation )
    {
        const int nominalSize = toIU( aPresentation.height );

        if( nominalSize <= 0 )
            return nominalSize;

        // PADS stroke text uses the schematic visual-size scale.  A named
        // system face is fitted metrically below; if KiCad cannot resolve that
        // face and falls back to its stroke font, treat it as stroke as well.
        KIFONT::FONT* sourceFont = nullptr;

        if( hasSystemFace( aPresentation ) )
        {
            sourceFont = KIFONT::FONT::GetFont(
                    aPresentation.font.text, aPresentation.bold, aPresentation.italic );
        }

        if( !sourceFont || sourceFont->IsStroke() )
        {
            return std::max( 1, static_cast<int>( std::llround(
                    static_cast<double>( nominalSize )
                    * ADVANCED_CFG::GetCfg().m_PadsSchTextHeightScale ) ) );
        }

        KIFONT::FONT* pinFont = KIFONT::FONT::GetFont();

        if( !pinFont )
            return nominalSize;

        const VECTOR2I nominal( nominalSize, nominalSize );
        const int sourceThickness = aPresentation.width > 0 ? toIU( aPresentation.width ) : 0;
        const KIFONT::METRICS& metrics = KIFONT::METRICS::Default();
        const VECTOR2I sourceExtents = sourceFont->StringBoundaryLimits(
                aCalibration, nominal, sourceThickness, aPresentation.bold, aPresentation.italic, metrics );
        const VECTOR2I pinExtents = pinFont->StringBoundaryLimits(
                aCalibration, nominal, 0, false, false, metrics );

        if( sourceExtents.x <= 0 || sourceExtents.y <= 0 || pinExtents.x <= 0 || pinExtents.y <= 0 )
            return nominalSize;

        const double widthRatio = static_cast<double>( sourceExtents.x ) / pinExtents.x;
        const double heightRatio = static_cast<double>( sourceExtents.y ) / pinExtents.y;

        // PADS system-font height is a character-cell measure.  Use the same
        // visual-height calibration validated for symbol REF/VALUE fields:
        // 97 mil PADS -> about 1.45 mm in KiCad.
        constexpr double PADS_PIN_TEXT_HEIGHT_CORRECTION = 0.5885217956;
        const double fitted = static_cast<double>( nominalSize )
                              * std::min( widthRatio, heightRatio )
                              * PADS_PIN_TEXT_HEIGHT_CORRECTION;
        return std::max( 1, static_cast<int>( std::llround( fitted ) ) );
    }


    // PADS V6/V7 leading backslash denotes an overbar (verified in Logic).
    // Preserve the model's raw name and leave ambiguous/internal escapes alone.
    wxString legacyPinDisplayName( const wxString& aName, uint16_t aVersion )
    {
        if( ( aVersion == 0x0006 || aVersion == 0x0007 )
            && aName.StartsWith( wxS( "\\" ) ) && aName.length() > 1 )
        {
            const wxString name = aName.Mid( 1 );

            if( !name.Contains( wxS( "\\" ) ) && !name.Contains( wxS( "{" ) )
                && !name.Contains( wxS( "}" ) ) )
            {
                return wxS( "~{" ) + name + wxS( "}" );
            }
        }

        return aName;
    }


    std::unique_ptr<SCH_PIN> makePin( const MODEL_PIN_DEFINITION& aPin, LIB_SYMBOL* aParent )
    {
        auto pin = std::make_unique<SCH_PIN>( aParent );

        wxLogDebug(
                wxS( "PADS PIN: def=%u number='%s' name='%s' pos=(%lld,%lld)" ),
                aPin.id.Value(),
                aPin.number.text,
                aPin.name.text,
                static_cast<long long>( aPin.position.x ),
                static_cast<long long>( aPin.position.y ) );

        pin->SetNumber( aPin.number.text );
        pin->SetName( legacyPinDisplayName( aPin.name.text, aPin.source.version ) );
        pin->SetPosition( localPoint( aPin.position ) );
        pin->SetOrientation( pinOrientation( aPin ) );

        int pinLength = toIU( aPin.length );

        // aPin.length is resolved by the binary parser from the actual
        // owning-symbol body attachment point when possible, with the
        // pin-decal-derived stem length as fallback.

        pin->SetLength( pinLength );
        pin->SetType( pinType( aPin.electricalType ) );

        GRAPHIC_PINSHAPE graphicShape = pinShape( aPin.graphicStyle );

        // PADS PINIEB is the active-low input wedge, not a bubble.
        if( aPin.decalName.text == wxS( "PINIEB" ) )
            graphicShape = GRAPHIC_PINSHAPE::INPUT_LOW;

        pin->SetShape( graphicShape );
        pin->SetVisible( aPin.presentation.visible );

        // Stroke pin text matches the cap height of same-size outline text, so the PADS face sets its size
        pin->SetNameTextSize( PADS_SCH_BINARY_BUILDER::TextSize( aPin.namePresentation ).y );
        pin->SetNumberTextSize( PADS_SCH_BINARY_BUILDER::TextSize( aPin.numberPresentation ).y );

        return pin;
    }


    void addPinStem( const MODEL_PIN_DEFINITION& aPin, LIB_SYMBOL* aParent, int aUnit )
    {
        if( !aPin.pinDecalGeometryResolved )
            return;

        const SOURCE_POINT stemVector = padsTerminalStemVector( aPin );
        const VECTOR2I     start = localPoint( aPin.position );
        const VECTOR2I     delta( toIU( stemVector.x ), -toIU( stemVector.y ) );

        if( delta.x == 0 && delta.y == 0 )
            return;

        auto stem = std::make_unique<SCH_SHAPE>( SHAPE_T::POLY, LAYER_DEVICE );
        stem->AddPoint( start );
        stem->AddPoint( start + delta );
        stem->SetStroke( STROKE_PARAMS( toIU( aPin.pinDecalStrokeWidth ),
                                        lineStyle( aPin.pinDecalLineStyle ) ) );
        stem->SetUnit( aUnit );
        aParent->AddDrawItem( stem.release() );
    }

    struct PADS_PIN_NAME_CANDIDATE
    {
        const MODEL_PIN_DEFINITION* pin = nullptr;
        wxString                    text;
        int                         unit = 0;
    };


#if defined( PADS_ENABLE_EXPLICIT_DIO_V_PIN_NAMES ) && PADS_ENABLE_EXPLICIT_DIO_V_PIN_NAMES

    VECTOR2I padsTerminalNameOffset( const MODEL_PIN_DEFINITION& aPin )
    {
        const double radians = static_cast<double>( aPin.angle ) * M_PI / 1800.0;
        const double c = std::cos( radians );
        const double s = std::sin( radians );

        double x = static_cast<double>( aPin.nameOffset.x ) * c
                   - static_cast<double>( aPin.nameOffset.y ) * s;
        double y = static_cast<double>( aPin.nameOffset.x ) * s
                   + static_cast<double>( aPin.nameOffset.y ) * c;

        if( ( aPin.presentationFlags & 0x0002 ) != 0 )
            x = -x;

        if( ( aPin.presentationFlags & 0x0004 ) != 0 )
            y = -y;

        return { toIU( static_cast<int64_t>( std::llround( x ) ) ),
                 -toIU( static_cast<int64_t>( std::llround( y ) ) ) };
    }


    std::unique_ptr<SCH_TEXT> makePadsPinNameText(
            const PADS_PIN_NAME_CANDIDATE& aCandidate,
            std::vector<PARSER_DIAGNOSTIC>& aDiagnostics )
    {
        const MODEL_PIN_DEFINITION& pin = *aCandidate.pin;

        auto text = std::make_unique<SCH_TEXT>(
                localPoint( pin.position ) + padsTerminalNameOffset( pin ),
                aCandidate.text, LAYER_DEVICE );

        text->SetUnit( aCandidate.unit );
        text->SetTextAngle( EDA_ANGLE( pin.nameAngle, TENTHS_OF_A_DEGREE_T ) );

        const int textSize =
                fittedPinTextSize( PADS_PIN_NAME_CALIBRATION, pin.namePresentation );

        if( textSize > 0 )
            text->SetTextSize( { textSize, textSize } );

        if( pin.namePresentation.width > 0 )
            text->SetTextThickness( toIU( pin.namePresentation.width ) );

        text->SetBold( pin.namePresentation.bold );
        text->SetItalic( pin.namePresentation.italic );

        GR_TEXT_H_ALIGN_T hJustify = GR_TEXT_H_ALIGN_LEFT;
        GR_TEXT_V_ALIGN_T vJustify = GR_TEXT_V_ALIGN_BOTTOM;

        PADS_COMMON::DecodeNineWayJustification(
                pin.nameJustification, hJustify, vJustify );

        if( ( pin.presentationFlags & 0x0002 ) != 0 )
        {
            if( hJustify == GR_TEXT_H_ALIGN_LEFT )
                hJustify = GR_TEXT_H_ALIGN_RIGHT;
            else if( hJustify == GR_TEXT_H_ALIGN_RIGHT )
                hJustify = GR_TEXT_H_ALIGN_LEFT;
        }

        if( ( pin.presentationFlags & 0x0004 ) != 0 )
        {
            if( vJustify == GR_TEXT_V_ALIGN_TOP )
                vJustify = GR_TEXT_V_ALIGN_BOTTOM;
            else if( vJustify == GR_TEXT_V_ALIGN_BOTTOM )
                vJustify = GR_TEXT_V_ALIGN_TOP;
        }

        text->SetHorizJustify( hJustify );
        text->SetVertJustify( vJustify );

        if( pin.namePresentation.underline )
        {
            aDiagnostics.push_back(
                    MakePropertyDiagnostic(
                            RPT_SEVERITY_WARNING, pin.namePresentation.source,
                            wxS( "underline" ), PROPERTY_DISPOSITION::UNSUPPORTED,
                            wxS( "PADS pin-name underline is unsupported" ) ) );
        }

        return text;
    }

#endif // PADS_ENABLE_EXPLICIT_DIO_V_PIN_NAMES


    struct MODEL_INDEX
    {
        using POINT_KEY = std::tuple<uint32_t, int64_t, int64_t>;
        using SHEET_POINT_KEY = std::tuple<uint32_t, int64_t, int64_t>;
        using PLACEMENT_PIN_KEY = std::pair<PLACEMENT_ID, PIN_ID>;

        explicit MODEL_INDEX( const PADS_SCH_MODEL& aModel )
        {
            for( const MODEL_SHEET& sheet : aModel.sheets )
                sheetsById.emplace( sheet.id, &sheet );

            for( const MODEL_PLACEMENT& placement : aModel.placements )
                placementsBySheet[placement.sheet.id].push_back( &placement );

            for( const MODEL_NET& net : aModel.nets )
            {
                netsById.emplace( net.id, &net );
                netsBySheet[net.sheet.id].push_back( &net );

                for( const MODEL_CONNECTION& connection : net.connections )
                {
                    for( const MODEL_CONNECTION_ENDPOINT& endpoint : connection.endpoints )
                    {
                        if( endpoint.kind == MODEL_ENDPOINT_KIND::PIN )
                        {
                            connectedPinPointsBySheet[net.sheet.id].insert(
                                    { endpoint.point.x, endpoint.point.y } );

                            if( endpoint.placement && endpoint.pin )
                            {
                                const PLACEMENT_PIN_KEY key{
                                    endpoint.placement->id,
                                    endpoint.pin->id
                                };

                                auto [owner, inserted] =
                                        netsByPlacementPin.emplace( key, &net );

                                if( !inserted && owner->second != &net )
                                {
                                    THROW_IO_ERROR(
                                            FormatParserError(
                                                    endpoint.source,
                                                    wxS( "placement pin belongs to multiple source nets" ) ) );
                                }
                            }
                        }
                    }

                    if( connection.vertices.size() < 2 )
                        continue;

                    endpointAdjacency[{ net.id.Value(), connection.vertices.front().x, connection.vertices.front().y }]
                            .push_back( connection.vertices[1] );
                    endpointAdjacency[{ net.id.Value(), connection.vertices.back().x, connection.vertices.back().y }]
                            .push_back( connection.vertices[connection.vertices.size() - 2] );

                    endpointAdjacencyBySheet[
                            { net.sheet.id.Value(), connection.vertices.front().x,
                              connection.vertices.front().y } ]
                            .push_back( connection.vertices[1] );
                    endpointAdjacencyBySheet[
                            { net.sheet.id.Value(), connection.vertices.back().x,
                              connection.vertices.back().y } ]
                            .push_back( connection.vertices[connection.vertices.size() - 2] );
                }
            }

            for( const MODEL_BUS& bus : aModel.buses )
                busesBySheet[bus.sheet.id].push_back( &bus );

            for( const MODEL_LABEL& label : aModel.labels )
                labelsBySheet[label.sheet.id].push_back( &label );

            for( const MODEL_JUNCTION& junction : aModel.junctions )
                junctionsBySheet[junction.sheet.id].push_back( &junction );

            for( const MODEL_TEXT& text : aModel.texts )
                textsBySheet[text.sheet.id].push_back( &text );

            for( const MODEL_PAGE_GRAPHIC& graphic : aModel.graphics )
                graphicsBySheet[graphic.sheet.id].push_back( &graphic );

            for( const MODEL_EMBEDDED_IMAGE& image : aModel.images )
                imagesBySheet[image.sheet.id].push_back( &image );

            for( const MODEL_SYMBOL_DEFINITION& definition : aModel.definitions )
            {
                definitionsById.emplace( definition.id, &definition );
                std::map<PIN_ID, const MODEL_PIN_DEFINITION*>& definitionPins = pinsByDefinition[definition.id];

                for( const MODEL_PIN_DEFINITION& pin : definition.pins )
                    definitionPins.emplace( pin.id, &pin );
            }

            for( const MODEL_PART_TYPE& partType : aModel.partTypes )
                partTypesById.emplace( partType.id, &partType );
        }

        template <typename T>
        static const std::vector<const T*>& ForSheet( const std::map<SHEET_ID, std::vector<const T*>>& aMap,
                                                      SHEET_ID                                         aSheet )
        {
            static const std::vector<const T*> empty;
            auto                               found = aMap.find( aSheet );
            return found == aMap.end() ? empty : found->second;
        }

        std::map<SHEET_ID, const MODEL_SHEET*>                       sheetsById;
        std::map<SHEET_ID, std::vector<const MODEL_PLACEMENT*>>      placementsBySheet;
        std::map<SHEET_ID, std::vector<const MODEL_NET*>>            netsBySheet;
        std::map<SHEET_ID, std::vector<const MODEL_BUS*>>            busesBySheet;
        std::map<SHEET_ID, std::vector<const MODEL_LABEL*>>          labelsBySheet;
        std::map<SHEET_ID, std::vector<const MODEL_JUNCTION*>>       junctionsBySheet;
        std::map<SHEET_ID, std::vector<const MODEL_TEXT*>>           textsBySheet;
        std::map<SHEET_ID, std::vector<const MODEL_PAGE_GRAPHIC*>>   graphicsBySheet;
        std::map<SHEET_ID, std::vector<const MODEL_EMBEDDED_IMAGE*>> imagesBySheet;
        std::map<NET_ID, const MODEL_NET*>                           netsById;
        std::map<POINT_KEY, std::vector<SOURCE_POINT>>               endpointAdjacency;
        std::map<SHEET_POINT_KEY, std::vector<SOURCE_POINT>>         endpointAdjacencyBySheet;
        std::map<SHEET_ID, std::set<std::pair<int64_t, int64_t>>>    connectedPinPointsBySheet;
        std::map<PLACEMENT_PIN_KEY, const MODEL_NET*>                          netsByPlacementPin;

        std::map<DEFINITION_ID, const MODEL_SYMBOL_DEFINITION*>                definitionsById;
        std::map<PART_TYPE_ID, const MODEL_PART_TYPE*>                         partTypesById;
        std::map<DEFINITION_ID, std::map<PIN_ID, const MODEL_PIN_DEFINITION*>> pinsByDefinition;
    };


    const MODEL_SHEET& sheetById( const MODEL_INDEX& aIndex, SHEET_ID aId )
    {
        auto sheet = aIndex.sheetsById.find( aId );

        if( sheet == aIndex.sheetsById.end() )
            THROW_IO_ERROR( wxS( "resolved sheet is missing during schematic staging" ) );

        return *sheet->second;
    }


    const MODEL_SYMBOL_DEFINITION& definitionById( const MODEL_INDEX& aIndex, DEFINITION_ID aId )
    {
        auto definition = aIndex.definitionsById.find( aId );

        if( definition == aIndex.definitionsById.end() )
            THROW_IO_ERROR( wxS( "resolved definition is missing during schematic staging" ) );

        return *definition->second;
    }


    const MODEL_PART_TYPE& partById( const MODEL_INDEX& aIndex, PART_TYPE_ID aId )
    {
        auto part = aIndex.partTypesById.find( aId );

        if( part == aIndex.partTypesById.end() )
            THROW_IO_ERROR( wxS( "resolved part type is missing during schematic staging" ) );

        return *part->second;
    }


    const MODEL_PIN_DEFINITION& pinById( const MODEL_INDEX& aIndex, const MODEL_SYMBOL_DEFINITION& aDefinition,
                                         PIN_ID aId )
    {
        auto definitionPins = aIndex.pinsByDefinition.find( aDefinition.id );

        if( definitionPins == aIndex.pinsByDefinition.end() )
            THROW_IO_ERROR( wxS( "resolved pin is missing during schematic staging" ) );

        auto pin = definitionPins->second.find( aId );

        if( pin == definitionPins->second.end() )
            THROW_IO_ERROR( wxS( "resolved pin is missing during schematic staging" ) );

        return *pin->second;
    }


    void addDefinitionUnit(
            const MODEL_INDEX& aIndex,
            LIB_SYMBOL* aLibrary,
            const MODEL_SYMBOL_DEFINITION& aDefinition,
            const MODEL_GATE* aGate,
            int aUnit,
            std::vector<PARSER_DIAGNOSTIC>& aDiagnostics,
            std::vector<PADS_PIN_NAME_CANDIDATE>& aPinNameCandidates,
            const std::vector<PLACED_PIN_REFERENCE>* aPlacementPins = nullptr,
            const MODEL_CONNECTOR_PIN* aConnectorPin = nullptr )
    {
        for( const MODEL_GRAPHIC& graphic : aDefinition.graphics )
        {
            if( graphic.kind == MODEL_GRAPHIC_KIND::TEXT )
            {
                // Only definition-owned text enters the experimental path.
                // The helper checks version, font, angle and justification.
                std::unique_ptr<SCH_TEXT> text = makeGraphicText( graphic, aDiagnostics, true );

                text->SetUnit( aUnit );
                aLibrary->AddDrawItem( text.release() );
            }
            else
            {
                std::unique_ptr<SCH_SHAPE> shape = makeShape( graphic, false, 0 );
                shape->SetUnit( aUnit );
                aLibrary->AddDrawItem( shape.release() );
            }
        }

        auto addPin = [&]( const PIN_REFERENCE& aPinReference,
                           size_t aPinOrdinal,
                           const PLACED_PIN_REFERENCE* aPlacedPin = nullptr )
        {
            const MODEL_PIN_DEFINITION& sourcePin =
                    pinById( aIndex, aDefinition, aPinReference.id );

            std::unique_ptr<SCH_PIN> pin = makePin( sourcePin, aLibrary );
            wxString                 displayName = sourcePin.name.text;
            constexpr int V6_PIN_TEXT_MILS = 50;

            if( aPlacedPin && aPlacedPin->hasLogicalIdentity )
            {
                pin->SetNumber( aPlacedPin->logicalNumber.text );
                displayName = aPlacedPin->logicalName.text;
                pin->SetName( legacyPinDisplayName( displayName, sourcePin.source.version ) );
                pin->SetType(
                        pinType(
                                aPlacedPin->logicalElectricalType ) );

                /*
                 * v0006 logical PIN text is placement-specific and is decoded
                 * from Local11 after the graphical CAEDECAL TERMINAL has
                 * already been materialized.
                 *
                 * The v6 graphical pin definition does not yet carry native
                 * name/number presentation metrics, so makePin() may have
                 * produced an effectively invisible text size.
                 *
                 * Diagnostic/default presentation until Walker closes native
                 * v6 pin text metrics.
                 */
                pin->SetNumberTextSize(
                        schIUScale.MilsToIU(
                                V6_PIN_TEXT_MILS ) );

                pin->SetNameTextSize(
                        schIUScale.MilsToIU(
                                V6_PIN_TEXT_MILS ) );

            }
            else if( aGate && aPinOrdinal < aGate->logicalPins.size() )
            {
                const MODEL_GATE_PIN& logicalPin =
                        aGate->logicalPins[aPinOrdinal];

                pin->SetNumber( logicalPin.number.text );
                displayName = logicalPin.name.text;
                pin->SetName( legacyPinDisplayName( displayName, sourcePin.source.version ) );
                pin->SetType( pinType( logicalPin.electricalType ) );

                // Normalized legacy multipart units use the same authored
                // pin presentation for every library instance of a unit.
                // Do not let the currently placed unit change the library.
                if( aGate->legacyUnitPresentation )
                {
                    const auto& presentation = *aGate->legacyUnitPresentation;
                    const int textSize = schIUScale.MilsToIU( V6_PIN_TEXT_MILS );
                    pin->SetNameTextSize( presentation.pinNamesVisible ? textSize : 0 );
                    pin->SetNumberTextSize( presentation.pinNumbersVisible ? textSize : 0 );
                }
            }

            if( aConnectorPin )
            {
                pin->SetNumber( aConnectorPin->number.text );
                displayName = aConnectorPin->name.text;
                pin->SetName( legacyPinDisplayName( displayName, sourcePin.source.version ) );
                pin->SetType( pinType( aConnectorPin->electricalType ) );
            }

#if defined( PADS_ENABLE_EXPLICIT_DIO_V_PIN_NAMES ) && PADS_ENABLE_EXPLICIT_DIO_V_PIN_NAMES
            if( !displayName.IsEmpty() && sourcePin.namePresentation.visible )
                aPinNameCandidates.push_back( { &sourcePin, displayName, aUnit } );
#endif

            // The v9 placed-pin bit 0x0020 can override the PART's
            // pin-number display state.  Keep this separate from the
            // placement-wide 0x10 hide flag, applied by makeLibrarySymbol.
            const MODEL_PIN_DEFINITION& numberSourcePin =
                    pinById( aIndex, aDefinition, aPinReference.id );

            if( numberSourcePin.source.version == 0x0009 )
            {
                bool numberVisible = numberSourcePin.numberPresentation.visible;

                if( aPlacementPins && aPinOrdinal < aPlacementPins->size() )
                    numberVisible = ( ( *aPlacementPins )[aPinOrdinal].numberPresentationFlags
                                      & 0x0020 ) != 0;

                if( !numberVisible )
                    pin->SetNumberTextSize( 0 );
                else if( !numberSourcePin.numberPresentation.visible )
                    pin->SetNumberTextSize( fittedPinTextSize(
                            PADS_PIN_NUMBER_CALIBRATION, numberSourcePin.numberPresentation ) );
            }

            pin->SetUnit( aUnit );
            aLibrary->AddDrawItem( pin.release() );
        };

        if( aPlacementPins && !aPlacementPins->empty() )
        {
            for( size_t pinOrdinal = 0;
                 pinOrdinal < aPlacementPins->size();
                 ++pinOrdinal )
            {
                const PLACED_PIN_REFERENCE& placedPin =
                        ( *aPlacementPins )[pinOrdinal];

                addPin(
                        placedPin,
                        pinOrdinal,
                        &placedPin );
            }
        }
        else if( aGate && !aGate->pins.empty() )
        {
            for( size_t pinOrdinal = 0; pinOrdinal < aGate->pins.size(); ++pinOrdinal )
                addPin( aGate->pins[pinOrdinal], pinOrdinal );
        }
        else
        {
            for( const MODEL_PIN_DEFINITION& sourcePin : aDefinition.pins )
            {
                std::unique_ptr<SCH_PIN> pin = makePin( sourcePin, aLibrary );

                // For v9, honor the PART/CAEDECAL default when no placed-pin
                // presentation override is available.
                if( sourcePin.source.version == 0x0009
                    && !sourcePin.numberPresentation.visible )
                    pin->SetNumberTextSize( 0 );


                if( aConnectorPin )
                {
                    pin->SetNumber( aConnectorPin->number.text );
                    pin->SetName( legacyPinDisplayName( aConnectorPin->name.text, sourcePin.source.version ) );
                    pin->SetType( pinType( aConnectorPin->electricalType ) );
                }

                pin->SetUnit( aUnit );
                aLibrary->AddDrawItem( pin.release() );
                addPinStem( sourcePin, aLibrary, aUnit );
            }
        }
    }


    // Keep every physical pin in the symbol, but draw only the lowest-numbered
    // visible pin of each exactly coincident stack within a unit/body style.
    void hideCoincidentPins( LIB_SYMBOL& aLibrary )
    {
        using PIN_GEOMETRY = std::tuple<int, int, int, int, int, int>;
        std::map<PIN_GEOMETRY, SCH_PIN*> visiblePins;

        for( SCH_ITEM& item : aLibrary.GetDrawItems() )
        {
            if( item.Type() != SCH_PIN_T )
                continue;

            auto* pin = static_cast<SCH_PIN*>( &item );

            if( !pin->IsVisible() )
                continue;

            const VECTOR2I pos = pin->GetPosition();
            const PIN_GEOMETRY key( pin->GetUnit(), pin->GetBodyStyle(), pos.x, pos.y,
                                    static_cast<int>( pin->GetOrientation() ), pin->GetLength() );
            auto [it, inserted] = visiblePins.emplace( key, pin );

            if( inserted )
                continue;

            if( StrNumCmpStrict( pin->GetNumber(), it->second->GetNumber() ) < 0 )
            {
                it->second->SetVisible( false );
                it->second = pin;
            }
            else
            {
                pin->SetVisible( false );
            }
        }
    }


    // Geometry is a presentation convention based on the definition's
    // default net, never on a particular instance's override.
    enum class SIGNAL_PIN_SIDE { TOP, BOTTOM, LEFT };

    SIGNAL_PIN_SIDE signalPinSide( const wxString& aName )
    {
        wxString name = aName;
        name.Trim( true ).Trim( false ).MakeUpper();

        if( name.StartsWith( wxS( "-" ) ) || name.StartsWith( wxS( "GND" ) )
            || name == wxS( "AGND" ) || name == wxS( "DGND" )
            || name == wxS( "CHGND" ) || name == wxS( "PGND" )
            || name == wxS( "0V" ) || name == wxS( "0" )
            || name == wxS( "+0V" ) || name == wxS( "0.0V" )
            || name == wxS( "VSS" ) || name == wxS( "VEE" ) )
            return SIGNAL_PIN_SIDE::BOTTOM;

        if( name.StartsWith( wxS( "+" ) ) || name == wxS( "VCC" )
            || name == wxS( "VDD" )
            || ( !name.IsEmpty() && name[0] >= '1' && name[0] <= '9'
                 && name.Contains( wxS( "V" ) ) ) )
            return SIGNAL_PIN_SIDE::TOP;

        return SIGNAL_PIN_SIDE::LEFT;
    }

    constexpr int SIGNAL_PIN_PITCH_MILS = 600;
    constexpr int SIGNAL_PIN_LATERAL_PITCH_MILS = 1000;

    struct SIGNAL_PIN_LAYOUT
    {
        int topCount = 0;
        int bottomCount = 0;
        int leftCount = 0;
        int pitch = SIGNAL_PIN_PITCH_MILS;
        int width = 600;
        int halfHeight = 350;
    };

    // Use the same dimensions for the library and support-sheet layout.
    SIGNAL_PIN_LAYOUT signalPinLayout( const MODEL_PART_TYPE& aPart )
    {
        SIGNAL_PIN_LAYOUT layout;
        size_t maxNameLength = 0;

        for( const MODEL_SIGNAL_PIN& signal : aPart.signalPins )
        {
            maxNameLength = std::max( maxNameLength, signal.name.text.length() );

            switch( signalPinSide( signal.name.text ) )
            {
            case SIGNAL_PIN_SIDE::TOP: ++layout.topCount; break;
            case SIGNAL_PIN_SIDE::BOTTOM: ++layout.bottomCount; break;
            case SIGNAL_PIN_SIDE::LEFT: ++layout.leftCount; break;
            }
        }

        const int nameRoom = 50 * static_cast<int>( maxNameLength );
        layout.pitch = std::max( SIGNAL_PIN_PITCH_MILS, 200 + nameRoom );
        layout.width = std::max( 600 + layout.pitch
                                    * std::max( 0, std::max( layout.topCount, layout.bottomCount ) - 1 ),
                                 400 + nameRoom );
        layout.halfHeight = std::max( 350 + nameRoom,
                                     300 + SIGNAL_PIN_LATERAL_PITCH_MILS
                                             * std::max( 0, layout.leftCount - 1 ) / 2 );
        return layout;
    }

    bool appendSignalPinUnit( LIB_SYMBOL& aLibrary, const MODEL_PART_TYPE& aPart,
                              int aNativeUnits, bool aShowNativeNames, bool aShowNativeNumbers )
    {
        if( aPart.signalPins.empty() || aNativeUnits < 1 )
            return false;

        std::set<wxString> numbers;

        for( const MODEL_SIGNAL_PIN& signal : aPart.signalPins )
        {
            if( signal.number.text.IsEmpty() || !numbers.insert( signal.number.text ).second )
            {
                wxLogMessage( wxS( "PADS SIGPIN UNIT skipped type=%s: missing or duplicate pin number" ),
                              aPart.name.text.c_str() );
                return false;
            }

        }

        for( SCH_ITEM& item : aLibrary.GetDrawItems() )
        {
            if( item.Type() == SCH_PIN_T
                && numbers.contains( static_cast<SCH_PIN&>( item ).GetNumber() ) )
            {
                wxLogMessage( wxS( "PADS SIGPIN UNIT skipped type=%s: pin already in native unit" ),
                              aPart.name.text.c_str() );
                return false;
            }

            // Unit zero denotes common graphics/pins, not native unit A.
            // A multiunit symbol with shared geometry needs separate handling
            // before the SIGPINS unit can be kept free of native content.
            if( aNativeUnits > 1 && item.GetUnit() == 0
                && ( item.Type() == SCH_PIN_T || item.Type() == SCH_SHAPE_T
                     || item.Type() == SCH_TEXT_T ) )
            {
                wxLogMessage( wxS( "PADS SIGPIN UNIT skipped type=%s: shared native unit content" ),
                              aPart.name.text.c_str() );
                return false;
            }
        }

        // The original single-unit geometry was authored as unit zero.
        // Move only its drawings and pins to A, leaving common fields alone.
        // Preserve the original visibility when enabling library-wide pin
        // name/number switches for the new unit.
        for( SCH_ITEM& item : aLibrary.GetDrawItems() )
        {
            if( aNativeUnits == 1 && item.GetUnit() == 0
                && ( item.Type() == SCH_PIN_T || item.Type() == SCH_SHAPE_T
                     || item.Type() == SCH_TEXT_T ) )
            {
                item.SetUnit( 1 );
            }

            if( item.Type() == SCH_PIN_T )
            {
                auto& pin = static_cast<SCH_PIN&>( item );

                if( !aShowNativeNames )
                    pin.SetNameTextSize( 0 );

                if( !aShowNativeNumbers )
                    pin.SetNumberTextSize( 0 );
            }
        }

        const int unit = aNativeUnits + 1;
        aLibrary.SetUnitCount( unit, false );
        aLibrary.LockUnits( true );
        aLibrary.SetShowPinNames( true );
        aLibrary.SetShowPinNumbers( true );

        // Use the existing KiCad local Y-down convention. The side is
        // stable across all instances of the same PARTTYPE.
        const auto mil = []( int aValue ) { return schIUScale.MilsToIU( aValue ); };
        const SIGNAL_PIN_LAYOUT layout = signalPinLayout( aPart );
        const int pitch = layout.pitch;
        const int width = layout.width;
        const int halfHeight = layout.halfHeight;
        const int textSize = mil( 50 );

        auto body = std::make_unique<SCH_SHAPE>( SHAPE_T::RECTANGLE, LAYER_DEVICE );
        body->SetStart( VECTOR2I( 0, mil( -halfHeight ) ) );
        body->SetEnd( VECTOR2I( mil( width ), mil( halfHeight ) ) );
        body->SetStroke( STROKE_PARAMS( mil( 10 ), LINE_STYLE::SOLID ) );
        body->SetFillMode( FILL_T::NO_FILL );
        body->SetUnit( unit );
        aLibrary.AddDrawItem( body.release() );

        auto title = std::make_unique<SCH_TEXT>(
                VECTOR2I( mil( width / 2 ), 0 ), wxS( "SIGPINS" ), LAYER_DEVICE );
        title->SetTextSize( VECTOR2I( textSize, textSize ) );
        title->SetUnit( unit );
        aLibrary.AddDrawItem( title.release() );

        int top = 0;
        int bottom = 0;
        int left = 0;
        // Round centered coordinates to the 50 mil grid.
        const auto centered = []( int aCenter, int aIndex, int aCount, int aPitch )
        {
            return 50 * ( ( aCenter + aIndex * aPitch - ( aCount - 1 ) * aPitch / 2 ) / 50 );
        };

        for( const MODEL_SIGNAL_PIN& signal : aPart.signalPins )
        {
            auto pin = std::make_unique<SCH_PIN>( &aLibrary );
            pin->SetNumber( signal.number.text );
            pin->SetName( signal.name.text );
            pin->SetType( ELECTRICAL_PINTYPE::PT_POWER_IN );

            switch( signalPinSide( signal.name.text ) )
            {
            case SIGNAL_PIN_SIDE::TOP:
                pin->SetPosition( VECTOR2I( mil( centered( width / 2, top++, layout.topCount, pitch ) ),
                                            mil( -halfHeight - 150 ) ) );
                pin->SetOrientation( PIN_ORIENTATION::PIN_DOWN );
                break;
            case SIGNAL_PIN_SIDE::BOTTOM:
                pin->SetPosition( VECTOR2I( mil( centered( width / 2, bottom++, layout.bottomCount, pitch ) ),
                                            mil( halfHeight + 150 ) ) );
                pin->SetOrientation( PIN_ORIENTATION::PIN_UP );
                break;
            case SIGNAL_PIN_SIDE::LEFT:
                pin->SetPosition( VECTOR2I( mil( -150 ),
                                            mil( centered( 0, left++, layout.leftCount, SIGNAL_PIN_LATERAL_PITCH_MILS ) ) ) );
                pin->SetOrientation( PIN_ORIENTATION::PIN_RIGHT );
                break;
            }

            pin->SetLength( mil( 150 ) );
            pin->SetNameTextSize( textSize );
            pin->SetNumberTextSize( textSize );
            pin->SetVisible( true );
            pin->SetUnit( unit );
            aLibrary.AddDrawItem( pin.release() );
        }

        return true;
    }


    std::unique_ptr<LIB_SYMBOL> makeLibrarySymbol( const MODEL_INDEX& aIndex, const MODEL_PLACEMENT& aPlacement,
                                                   std::vector<PARSER_DIAGNOSTIC>& aDiagnostics, wxString& aReference,
                                                   int& aUnit, bool& aHasSignalUnit )
    {
        aHasSignalUnit = false;
        const MODEL_PART_TYPE& part = partById( aIndex, aPlacement.partType.id );
        wxString               libraryName = part.name.text;
        const bool legacyNormalizedUnits = !part.gates.empty()
                                     && part.gates.front().legacyUnitPresentation.has_value();

        // Preserve the established connector library identity. Ordinary
        // multipart groups can share an equivalent complete library variant.
        if( legacyNormalizedUnits && std::ranges::any_of( part.properties,
                []( const SOURCE_PROPERTY& aProperty )
                {
                    return aProperty.name.text == wxS( "legacy_connector_global_part" );
                } ) )
            libraryName += wxString::Format( wxS( "_CON_%u" ), part.id.Value() );

        auto                   library = std::make_unique<LIB_SYMBOL>( libraryName );
        const MODEL_GATE*      connectorGate = nullptr;
        std::vector<PADS_PIN_NAME_CANDIDATE> pinNameCandidates;

        for( const MODEL_GATE& gate : part.gates )
        {
            if( !gate.connectorPins.empty() )
            {
                connectorGate = &gate;
                break;
            }
        }

        if( connectorGate )
        {
            const MODEL_SYMBOL_DEFINITION& definition = definitionById( aIndex, aPlacement.definition.id );
            library->SetUnitCount( static_cast<int>( connectorGate->connectorPins.size() ), false );
            library->LockUnits( true );
            aReference = aPlacement.reference.text.BeforeLast( '-' );

            if( aReference.IsEmpty() )
                aReference = aPlacement.reference.text;

            aUnit = static_cast<int>( aPlacement.unit );

            for( size_t index = 0; index < connectorGate->connectorPins.size(); ++index )
            {
                const MODEL_CONNECTOR_PIN& connectorPin = connectorGate->connectorPins[index];
                addDefinitionUnit(aIndex,
                        library.get(),
                        definition,
                        connectorGate,
                        static_cast<int>( index + 1 ),
                        aDiagnostics,
                        pinNameCandidates,
                        &aPlacement.pins,
                        &connectorPin);

                if( aPlacement.reference.text.EndsWith( wxS( "-" ) + connectorPin.number.text ) )
                    aUnit = static_cast<int>( index + 1 );
            }
        }
        else if( legacyNormalizedUnits || part.gates.size() > 1 )
        {
            library->SetUnitCount( static_cast<int>( part.gates.size() ), false );
            library->LockUnits( true );
            aReference = aPlacement.reference.text.BeforeLast( '-' );

            if( aReference.IsEmpty() )
                aReference = aPlacement.reference.text;

            for( const MODEL_GATE& gate : part.gates )
            {
                const DEFINITION_ID definitionId =
                        !legacyNormalizedUnits && gate.unit == aPlacement.unit
                                ? aPlacement.definition.id : gate.definition.id;
                const MODEL_SYMBOL_DEFINITION&           definition = definitionById( aIndex, definitionId );
                const std::vector<PLACED_PIN_REFERENCE>* placementPins =
                        !legacyNormalizedUnits && gate.unit == aPlacement.unit ? &aPlacement.pins : nullptr;
                addDefinitionUnit(aIndex,
                        library.get(),
                        definition,
                        &gate,
                        static_cast<int>( gate.unit ),
                        aDiagnostics,
                        pinNameCandidates,
                        placementPins);
            }
        }
        else
        {
            const MODEL_SYMBOL_DEFINITION& definition = definitionById( aIndex, aPlacement.definition.id );
            const MODEL_GATE*              gate = part.gates.empty() ? nullptr : &part.gates.front();
            addDefinitionUnit(aIndex,
                    library.get(),
                    definition,
                    gate,
                    0,
                    aDiagnostics,
                    pinNameCandidates,
                    &aPlacement.pins);
        }

        for( const MODEL_SIGNAL_PIN& signalPin : part.signalPins )
        {
            // V6/V7 defaults now share the model, but must not activate
            // implicit hidden connections before the explicit SIGPINS builder.
            if( signalPin.legacyPinWord )
                continue;

            auto pin = std::make_unique<SCH_PIN>( library.get() );
            pin->SetNumber( signalPin.number.text );
            pin->SetName( signalPin.name.text );
            pin->SetType( ELECTRICAL_PINTYPE::PT_POWER_IN );
            pin->SetVisible( false );
            pin->SetLength( 0 );
            library->AddDrawItem( pin.release() );
        }

#if defined( PADS_ENABLE_EXPLICIT_DIO_V_PIN_NAMES ) && PADS_ENABLE_EXPLICIT_DIO_V_PIN_NAMES
        // Experimental opt-in workaround for PADS symbols such as DIO-V:
        // render pin names as explicit SCH_TEXT at the authored PADS positions.
        const bool usePadsPinNamePlacement =
                !legacyNormalizedUnits && aPlacement.pinNamesVisible
                && !pinNameCandidates.empty()
                && std::ranges::all_of(
                        pinNameCandidates,
                        []( const PADS_PIN_NAME_CANDIDATE& aCandidate )
                        {
                            return aCandidate.pin
                                   && aCandidate.pin->decalName.text.Contains( wxS( "VRT" ) );
                        } );

        if( usePadsPinNamePlacement )
        {
            for( const PADS_PIN_NAME_CANDIDATE& candidate : pinNameCandidates )
            {
                std::unique_ptr<SCH_TEXT> pinName =
                        makePadsPinNameText( candidate, aDiagnostics );
                library->AddDrawItem( pinName.release() );
            }
        }

        bool showNativeNames = aPlacement.pinNamesVisible && !usePadsPinNamePlacement;
#else
        // Default behavior: native KiCad pin-name rendering only.
        bool showNativeNames = aPlacement.pinNamesVisible;
#endif

        bool showNativeNumbers = aPlacement.pinNumbersVisible;

        if( legacyNormalizedUnits )
        {
            // Unit-specific sizes above retain native visibility.  These
            // library-wide switches must be identical for all placements.
            showNativeNames = std::ranges::any_of( part.gates,
                    []( const MODEL_GATE& aGate )
                    {
                        return aGate.legacyUnitPresentation->pinNamesVisible;
                    } );
            showNativeNumbers = std::ranges::any_of( part.gates,
                    []( const MODEL_GATE& aGate )
                    {
                        return aGate.legacyUnitPresentation->pinNumbersVisible;
                    } );
        }

        library->SetShowPinNames( showNativeNames );
        library->SetShowPinNumbers( showNativeNumbers );

        // 22p: preview the new library unit in V6/V7 only.  These versions
        // had no hidden SIGPIN connections in 22o.  V9/VD keep their existing
        // behavior until the auxiliary-sheet builder can replace it safely.
        // No instance assignment is used as library content.
        if( !connectorGate && !aPlacement.hierarchical && !part.signalPins.empty()
            && ( part.source.version == 0x0006 || part.source.version == 0x0007 )
            && std::ranges::all_of( part.signalPins,
                    []( const MODEL_SIGNAL_PIN& aPin ) { return aPin.legacyPinWord.has_value(); } ) )
        {
            const int nativeUnits = std::max( 1, static_cast<int>( part.gates.size() ) );
            aHasSignalUnit = appendSignalPinUnit( *library, part, nativeUnits,
                                                  showNativeNames, showNativeNumbers );

            if( aHasSignalUnit )
            {
                if( nativeUnits == 1 )
                    aUnit = 1;

                wxLogMessage( wxS( "PADS SIGPIN UNIT ref=%s native=%d extra=%d pins=%zu (library prepared)" ),
                              aReference.c_str(), nativeUnits, nativeUnits + 1, part.signalPins.size() );
            }
        }

        hideCoincidentPins( *library );

        return library;
    }


    void applyField( SCH_SYMBOL* aSymbol, const MODEL_FIELD& aSource,
                     std::vector<PARSER_DIAGNOSTIC>& aDiagnostics, bool aForceHidden = false )
    {
        SCH_FIELD*            field = nullptr;
        PADS_ATTRIBUTE_MAPPER mapper;
        const std::string     padsName = aSource.name.text.ToStdString();
        const std::string     mappedName = mapper.GetKiCadFieldName( padsName );

        if( mapper.IsReferenceField( padsName ) )
        {
            field = aSymbol->GetField( FIELD_T::REFERENCE );
        }
        else if( mapper.IsPartTypeField( padsName ) )
        {
            const wxString fieldName = wxString::FromUTF8( PADS_ATTRIBUTE_MAPPER::FIELD_PART_TYPE );
            field = aSymbol->GetField( fieldName );

            if( !field )
            {
                SCH_FIELD newField( aSymbol, FIELD_T::USER, fieldName );
                aSymbol->AddField( newField );
                field = aSymbol->GetField( fieldName );
            }
        }
        else if( mapper.IsValueField( padsName ) )
        {
            field = aSymbol->GetField( FIELD_T::VALUE );
        }
        else if( mapper.IsFootprintField( padsName ) )
        {
            field = aSymbol->GetField( FIELD_T::FOOTPRINT );
        }
        else
        {
            const wxString fieldName = wxString::FromUTF8( mappedName );
            field = aSymbol->GetField( fieldName );

            if( !field )
            {
                SCH_FIELD newField( aSymbol, FIELD_T::USER, fieldName );
                aSymbol->AddField( newField );
                field = aSymbol->GetField( fieldName );
            }
        }

        if( !field )
            THROW_IO_ERROR( FormatParserError( aSource.source, wxS( "could not stage symbol field" ) ) );

        field->SetText( aSource.value.text );

        // Placement-field coordinates are local to the PADS CAEDECAL.  SCH_FIELD::SetPosition()
        // accepts a sheet coordinate and converts it back through the parent symbol, so first
        // transform the authored local offset into the placed symbol's sheet orientation.
        VECTOR2I fieldOffset =
                aSymbol->GetTransform().TransformCoordinate( localPoint( aSource.position ) );

        field->SetPosition( aSymbol->GetPosition() + fieldOffset );
        field->SetTextAngle( EDA_ANGLE( aSource.angle, TENTHS_OF_A_DEGREE_T ) );
        MODEL_TEXT_PRESENTATION fieldPresentation = aSource.presentation;

        // Outline-font field heights are Windows character-cell sizes and retain
        // the calibrated visual/em conversion in applyTextPresentation().
        // Stroke-font fields instead need KiCad's independent PADS schematic
        // width and height factors, exactly as in the ASCII importer.  Limit
        // this adjustment to placed component fields: do not change pin text,
        // NETNAMES, page text, or the embedded worksheet.
        applyTextPresentation( field, fieldPresentation,
                               !aForceHidden && aSource.visible && fieldPresentation.visible, aDiagnostics );

        // Stroke and outline size are handled by applyTextPresentation().
    }


    /**
     * Give the symbol a name no other content shares, and return that name. Placements of one part
     * type that differ - a hidden pin number, a different gate's pins - are different symbols.
     */
    wxString resolveLibrarySymbolName( LIBRARY_SYMBOL_VARIANTS& aVariantsByName, LIB_SYMBOL* aSymbol,
                                       bool aCompareUnits )
    {
        // Complete physical gate tables must agree on unit assignments as
        // well as shape and pin content before a library variant is reused.
        const int compareFlags = aCompareUnits ? ~LIB_SYMBOL::COMPARE_FLAGS::UUID
                                               : ~( LIB_SYMBOL::COMPARE_FLAGS::UNIT
                                                    | LIB_SYMBOL::COMPARE_FLAGS::UUID );
        auto&     variants = aVariantsByName[aSymbol->GetName()];

        for( const auto& [candidate, resolvedName] : variants )
        {
            if( candidate->Compare( *aSymbol, compareFlags ) == 0 )
                return resolvedName;
        }

        wxString resolved = aSymbol->GetName();

        if( !variants.empty() )
            resolved = wxString::Format( wxS( "%s_%zu" ), resolved, variants.size() );

        variants.emplace_back( std::make_unique<LIB_SYMBOL>( *aSymbol ), resolved );
        return resolved;
    }


    std::unique_ptr<SCH_SYMBOL> makeSymbol( LIBRARY_SYMBOL_VARIANTS& aVariantsByName, const MODEL_INDEX& aIndex,
                                            const MODEL_PLACEMENT& aPlacement, const SCH_SHEET_PATH& aPath,
                                            int aPageHeight, std::vector<PARSER_DIAGNOSTIC>& aDiagnostics,
                                            bool* aHasSignalUnit = nullptr )
    {
        wxString                    reference = aPlacement.reference.text;
        int                         unit = static_cast<int>( aPlacement.unit );
        bool hasSignalUnit = false;
        std::unique_ptr<LIB_SYMBOL> library = makeLibrarySymbol( aIndex, aPlacement, aDiagnostics,
                                                                reference, unit, hasSignalUnit );
        const MODEL_PART_TYPE& part = partById( aIndex, aPlacement.partType.id );
        const bool normalizedUnits = !part.gates.empty() && part.gates.front().legacyUnitPresentation;
        const wxString libraryName = resolveLibrarySymbolName( aVariantsByName, library.get(),
                                                               normalizedUnits || hasSignalUnit );

        library->SetName( libraryName );

        auto   symbol = std::make_unique<SCH_SYMBOL>();
        LIB_ID libId;
        libId.SetLibNickname( LIB_ID::FixIllegalLibNicknameChars( wxS( "pads_import" ) ) );
        libId.SetLibItemName( LIB_ID::FixIllegalLibItemChars( libraryName ) );
        symbol->SetLibId( libId );
        symbol->SetExcludedFromBoard( library->GetGraphicalPins( ALL_UNITS, ALL_BODY_STYLES ).empty() );
        symbol->SetLibSymbol( library.release() );
        symbol->SetPosition( pagePoint( aPlacement.position, aPageHeight ) );

        const int angle = NormalizeAngle( aPlacement.angle );
        int       orientation = SYM_ORIENT_0;

        switch( angle )
        {
        case 900:  orientation = SYM_ORIENT_90;  break;
        case 1800: orientation = SYM_ORIENT_180; break;
        case 2700: orientation = SYM_ORIENT_270; break;
        default:                                 break;
        }

        if( aPlacement.mirrorFlags & 1 )
            orientation |= SYM_MIRROR_Y;

        if( aPlacement.mirrorFlags & 2 )
            orientation |= SYM_MIRROR_X;

        symbol->SetOrientation( orientation );

        symbol->SetUnit( unit );
        symbol->SetRef( &aPath, reference );
        symbol->AddHierarchicalReference( aPath.Path(), reference, unit );


        /*
         * v0006 placed REF-DES anchor.
         *
         * referencePosition is already transformed into absolute MODEL/page
         * coordinates by the parser.  Do not pass it through the symbol
         * transform again or PART rotation/mirror would be applied twice.
         *
         * Walker v0.35.8 closes the anchor but not yet the final rendered
         * justification, glyph rotation/mirror compensation or width
         * semantics.  Therefore only native position is applied here.
         */
        if( aPlacement.hasReferencePlacement )
        {
            if( SCH_FIELD* field =
                        symbol->GetField( FIELD_T::REFERENCE ) )
            {
                field->SetPosition(
                        pagePoint(
                                aPlacement.referencePosition,
                                aPageHeight ) );
            }
        }

        // PART-TYPE is an inline placement field. Value, when present, is a
        // separate component attribute/custom field. Do not use PART-TYPE as
        // a fallback for an absent Value.
        symbol->SetValueFieldText( wxEmptyString, &aPath );

        for( const MODEL_FIELD& field : aPlacement.fields )
        {
            // "*" is an unassigned PADS label slot and draws nothing.
            if( field.name.text == wxS( "*" ) )
                continue;

            applyField( symbol.get(), field, aDiagnostics );
        }

        // The native REF-DES field contains the original unit suffix.
        // Keep its presentation, but retain the normalized physical reference.
        if( normalizedUnits || hasSignalUnit )
            symbol->SetRef( &aPath, reference );

        if( aHasSignalUnit )
            *aHasSignalUnit = hasSignalUnit;

        return symbol;
    }


    PAGE_INFO pageInfo( const MODEL_SHEET& aSheet )
    {
        PAGE_INFO page;
        page.SetWidthMils( static_cast<int>( aSheet.pageSize.x / 2 ) );
        page.SetHeightMils( static_cast<int>( aSheet.pageSize.y / 2 ) );
        return page;
    }


    // Keyed by lower-case PADS name; fields with no KiCad counterpart take the unclaimed comment slots
    std::map<wxString, wxString> titleBlockVariables( const MODEL_SHEET& aSheet )
    {
        static const std::map<wxString, wxString> namedFields = {
            { wxS( "title" ), wxS( "TITLE" ) },           { wxS( "revision" ), wxS( "REVISION" ) },
            { wxS( "date" ), wxS( "ISSUE_DATE" ) },       { wxS( "drawn date" ), wxS( "ISSUE_DATE" ) },
            { wxS( "company name" ), wxS( "COMPANY" ) },  { wxS( "designed" ), wxS( "COMMENT1" ) },
            { wxS( "des date" ), wxS( "COMMENT2" ) },     { wxS( "drawn by" ), wxS( "COMMENT3" ) },
            { wxS( "checked by" ), wxS( "COMMENT4" ) },   { wxS( "checked date" ), wxS( "COMMENT5" ) },
            { wxS( "approved" ), wxS( "COMMENT6" ) },     { wxS( "app date" ), wxS( "COMMENT7" ) },
            { wxS( "drawing number" ), wxS( "COMMENT8" ) }, { wxS( "scale" ), wxS( "COMMENT9" ) }
        };

        std::map<wxString, wxString> variables;
        std::set<wxString>           claimed;
        std::vector<wxString>        unnamed;
        bool                         hasCompanyName = false;

        for( const MODEL_FIELD& field : aSheet.titleBlockFields )
        {
            const wxString name = field.name.text.Lower();

            if( auto named = namedFields.find( name ); named != namedFields.end() )
            {
                variables[name] = named->second;
                claimed.insert( named->second );
                hasCompanyName |= named->second == wxS( "COMPANY" ) && !field.value.text.IsEmpty();
            }
            else if( name != wxS( "code" ) )
            {
                unnamed.push_back( name );
            }
        }

        // Templates such as DRW5982 carry the company in the code field
        if( !hasCompanyName )
            variables[wxS( "code" )] = wxS( "COMPANY" );

        int comment = 0;

        for( const wxString& name : unnamed )
        {
            if( variables.contains( name ) )
                continue;

            while( comment < 9 && claimed.contains( wxString::Format( wxS( "COMMENT%d" ), comment + 1 ) ) )
                ++comment;

            if( comment == 9 )
                break;

            variables[name] = wxString::Format( wxS( "COMMENT%d" ), ++comment );
        }

        return variables;
    }


    constexpr const char* PADS_IMPORTER_REVISION = "23p";


    void applyTitleBlock( SCH_SCREEN* aScreen, const MODEL_SHEET& aSheet,
                          uint16_t aVersion, uint16_t aSubversion,
                          const wxString& aSourcePath )
    {
        TITLE_BLOCK                        title;
        const std::map<wxString, wxString> variables = titleBlockVariables( aSheet );
        title.SetTitle( aSheet.title.text );

        for( const MODEL_FIELD& field : aSheet.titleBlockFields )
        {
            auto variable = variables.find( field.name.text.Lower() );

            if( variable == variables.end() )
                continue;

            const wxString& value = field.value.text;
            wxString        commentNumber;
            long            comment = 0;

            if( variable->second == wxS( "TITLE" ) )
            {
                title.SetTitle( value );
            }
            else if( variable->second == wxS( "REVISION" ) )
            {
                title.SetRevision( value );
            }
            else if( variable->second == wxS( "ISSUE_DATE" ) )
            {
                title.SetDate( value );
            }
            else if( variable->second == wxS( "COMPANY" ) )
            {
                // An empty company name must not clear a code that fills the same slot
                if( !value.IsEmpty() )
                    title.SetCompany( value );
            }
            else if( variable->second.StartsWith( wxS( "COMMENT" ), &commentNumber )
                     && commentNumber.ToLong( &comment ) )
            {
                title.SetComment( comment - 1, value );
            }
        }

        // The imported PADS worksheet maps its "scale" field to KiCad
        // COMMENT9.  Reuse that slot for binary-format provenance.
        title.SetComment(
                8,
                wxString::Format(
                        wxS( "binary: v0x%04X | subversion: 0x%04X" ),
                        static_cast<unsigned int>( aVersion ),
                        static_cast<unsigned int>( aSubversion ) ) );

        title.SetComment( 5, aSourcePath );
        title.SetComment(
                6, wxS( "PADS importer: patch " )
                   + wxString::FromUTF8( PADS_IMPORTER_REVISION ) );

        aScreen->SetTitleBlock( title );
    }


    std::string quoteWorksheetText( const wxString& aText )
    {
        std::string result;

        for( char character : std::string( aText.utf8_str() ) )
        {
            if( character == '\\' || character == '"' )
                result.push_back( '\\' );

            if( character == '\n' )
                result += "\\n";
            else if( character != '\r' )
                result.push_back( character );
        }

        return result;
    }


    // PADS worksheet text naming a title field draws its value, so emit the field's variable or value
    std::string worksheetText( const wxString& aText, const MODEL_SHEET& aSheet,
                               const std::map<wxString, wxString>& aTitleVariables )
    {
        static const std::map<wxString, std::string> sheetVariables = {
            { wxS( "Sheet Number" ), "${#}" },
            { wxS( "Number of Sheets" ), "${##}" },
            { wxS( "Sheet Name" ), "${SHEETNAME}" },
            { wxS( "Sheet Size" ), "${PAPER}" }
        };

        if( auto found = sheetVariables.find( aText ); found != sheetVariables.end() )
            return found->second;

        auto field = std::ranges::find_if( aSheet.titleBlockFields,
                                           [&]( const MODEL_FIELD& aField )
                                           {
                                               return aField.name.text == aText;
                                           } );

        if( field == aSheet.titleBlockFields.end() )
            return quoteWorksheetText( aText );

        if( auto found = aTitleVariables.find( aText.Lower() ); found != aTitleVariables.end() )
            return "${" + found->second.ToStdString() + "}";

        return quoteWorksheetText( field->value.text );
    }


    double worksheetX( const SOURCE_POINT& aPoint, const SOURCE_POINT& aPageSize )
    {
        return static_cast<double>( aPageSize.x - aPoint.x ) * 0.0127;
    }


    double worksheetY( const SOURCE_POINT& aPoint )
    {
        return static_cast<double>( aPoint.y ) * 0.0127;
    }


    void appendWorksheetLine( std::ostringstream& aOutput, const SOURCE_POINT& aStart, const SOURCE_POINT& aEnd,
                              const SOURCE_POINT& aPageSize, int64_t aWidth )
    {
        aOutput << "  (line (name \"\") (start " << worksheetX( aStart, aPageSize ) << ' ' << worksheetY( aStart )
                << ") (end " << worksheetX( aEnd, aPageSize ) << ' ' << worksheetY( aEnd ) << ')';

        if( aWidth > 0 )
            aOutput << " (linewidth " << static_cast<double>( aWidth ) * 0.0127 << ')';

        aOutput << ")\n";
    }


    std::string serializeWorksheet( const MODEL_WORKSHEET& aWorksheet, const MODEL_SHEET& aSheet )
    {
        std::ostringstream output;
        output.imbue( std::locale::classic() );
        output.precision( 8 );
        output << "(kicad_wks (version 20220228) (generator pads_import)\n"
                  "  (setup (textsize 1.27 1.27) (linewidth 0) (textlinewidth 0)"
                  " (left_margin 0) (right_margin 0) (top_margin 0) (bottom_margin 0))\n";

        const std::map<wxString, wxString> titleVariables = titleBlockVariables( aSheet );

        for( const MODEL_GRAPHIC& graphic : aWorksheet.graphics )
        {
            if( graphic.kind == MODEL_GRAPHIC_KIND::TEXT )
            {
                if( graphic.points.empty() || !graphic.presentation.visible )
                    continue;

                // V6 SIZED has literal template labels and independent
                // sheet-local title values; geometric FIELD inference is
                // not evidence of a native variable reference.
                const std::string renderedText =
                        aWorksheet.source.version == 0x0006
                                && aWorksheet.name.text == wxS( "SIZED" )
                        ? quoteWorksheetText( graphic.text.text )
                        : worksheetText( graphic.text.text, aSheet, titleVariables );

                output << "  (tbtext \"" << renderedText
                       << "\" (name \"\") (pos " << worksheetX( graphic.points.front(), aSheet.pageSize ) << ' '
                       << worksheetY( graphic.points.front() );

                if( graphic.angle != 0 )
                    output << ") (rotate " << static_cast<double>( graphic.angle ) / 10.0;

                VECTOR2I size =
                        PADS_SCH_BINARY_BUILDER::TextSize(
                                graphic.presentation );

                // Fit literal text only. Title fields and worksheet
                // variables may change after the schematic is imported.
                if( renderedText == quoteWorksheetText( graphic.text.text ) )
                {
                    size = fittedStrokeTextSize(
                            graphic.text.text, graphic.presentation );
                }
                output << ") (font";

                if( hasSystemFace( graphic.presentation ) )
                    output << " (face \"" << quoteWorksheetText( graphic.presentation.font.text ) << "\")";

                output << " (size " << schIUScale.IUTomm( size.x ) << ' ' << schIUScale.IUTomm( size.y ) << ')';

                if( graphic.presentation.width > 0 )
                    output << " (linewidth " << static_cast<double>( graphic.presentation.width ) * 0.0127 << ')';

                if( graphic.presentation.bold )
                    output << " bold";

                if( graphic.presentation.italic )
                    output << " italic";

                output << ')';

                if( graphic.presentation.horizontalJustification != MODEL_JUSTIFICATION::LEFT
                    || graphic.presentation.verticalJustification != MODEL_JUSTIFICATION::CENTER )
                {
                    output << " (justify";

                    if( graphic.presentation.horizontalJustification == MODEL_JUSTIFICATION::CENTER )
                        output << " center";
                    else if( graphic.presentation.horizontalJustification == MODEL_JUSTIFICATION::RIGHT )
                        output << " right";

                    if( graphic.presentation.verticalJustification == MODEL_JUSTIFICATION::LEFT )
                        output << " top";
                    else if( graphic.presentation.verticalJustification == MODEL_JUSTIFICATION::RIGHT )
                        output << " bottom";

                    output << ')';
                }

                output << ")\n";
                continue;
            }

            if( graphic.kind == MODEL_GRAPHIC_KIND::CIRCLE && graphic.points.size() >= 2 )
            {
                const SOURCE_POINT& first = graphic.points[0];
                const SOURCE_POINT& second = graphic.points[1];
                const double        centerX = ( static_cast<double>( first.x ) + second.x ) / 2.0;
                const double        centerY = ( static_cast<double>( first.y ) + second.y ) / 2.0;
                const double        radius = std::hypot( static_cast<double>( second.x - first.x ),
                                                         static_cast<double>( second.y - first.y ) )
                                      / 2.0;
                constexpr int segments = 64;

                for( int segment = 0; segment < segments; ++segment )
                {
                    const double firstAngle = 2.0 * M_PI * segment / segments;
                    const double secondAngle = 2.0 * M_PI * ( segment + 1 ) / segments;
                    SOURCE_POINT start{ KiROUND( centerX + radius * std::cos( firstAngle ) ),
                                        KiROUND( centerY + radius * std::sin( firstAngle ) ), graphic.source };
                    SOURCE_POINT end{ KiROUND( centerX + radius * std::cos( secondAngle ) ),
                                      KiROUND( centerY + radius * std::sin( secondAngle ) ), graphic.source };
                    appendWorksheetLine( output, start, end, aSheet.pageSize, graphic.strokeWidth );
                }

                continue;
            }

            if( isPolarEllipticalArc( graphic ) )
            {
                const auto points = ellipticalArcPoints( graphic );

                for( size_t i = 1; i < points.size(); ++i )
                {
                    appendWorksheetLine(
                            output, points[i - 1], points[i],
                            aSheet.pageSize, graphic.strokeWidth );
                }

                continue;
            }

            if( graphic.kind == MODEL_GRAPHIC_KIND::ARC )
            {
                const double startAngle =
                        std::atan2( static_cast<double>( graphic.arcBoundsStart.y - graphic.arcCenter.y ),
                                    static_cast<double>( graphic.arcBoundsStart.x - graphic.arcCenter.x ) );
                const double sweep = static_cast<double>( graphic.arcSweepAngle ) * M_PI / 1800.0
                                     * ( graphic.arcClockwise ? -1.0 : 1.0 );
                const int    segments = std::max( 1, static_cast<int>( std::ceil( std::abs( sweep ) * 16.0 / M_PI ) ) );
                const double radius =
                        std::hypot( static_cast<double>( graphic.arcBoundsStart.x - graphic.arcCenter.x ),
                                    static_cast<double>( graphic.arcBoundsStart.y - graphic.arcCenter.y ) );

                for( int segment = 0; segment < segments; ++segment )
                {
                    const double angle1 = startAngle + sweep * segment / segments;
                    const double angle2 = startAngle + sweep * ( segment + 1 ) / segments;
                    SOURCE_POINT start{ KiROUND( graphic.arcCenter.x + radius * std::cos( angle1 ) ),
                                        KiROUND( graphic.arcCenter.y + radius * std::sin( angle1 ) ), graphic.source };
                    SOURCE_POINT end{ KiROUND( graphic.arcCenter.x + radius * std::cos( angle2 ) ),
                                      KiROUND( graphic.arcCenter.y + radius * std::sin( angle2 ) ), graphic.source };
                    appendWorksheetLine( output, start, end, aSheet.pageSize, graphic.strokeWidth );
                }

                continue;
            }

            if( graphic.kind == MODEL_GRAPHIC_KIND::RECTANGLE && graphic.points.size() >= 2 )
            {
                const SOURCE_POINT topLeft{ graphic.points[0].x, graphic.points[0].y, graphic.source };
                const SOURCE_POINT topRight{ graphic.points[1].x, graphic.points[0].y, graphic.source };
                const SOURCE_POINT bottomRight{ graphic.points[1].x, graphic.points[1].y, graphic.source };
                const SOURCE_POINT bottomLeft{ graphic.points[0].x, graphic.points[1].y, graphic.source };
                appendWorksheetLine( output, topLeft, topRight, aSheet.pageSize, graphic.strokeWidth );
                appendWorksheetLine( output, topRight, bottomRight, aSheet.pageSize, graphic.strokeWidth );
                appendWorksheetLine( output, bottomRight, bottomLeft, aSheet.pageSize, graphic.strokeWidth );
                appendWorksheetLine( output, bottomLeft, topLeft, aSheet.pageSize, graphic.strokeWidth );
                continue;
            }

            for( size_t point = 1; point < graphic.points.size(); ++point )
            {
                appendWorksheetLine( output, graphic.points[point - 1], graphic.points[point], aSheet.pageSize,
                                     graphic.strokeWidth );
            }
        }

        output << ")\n";
        return output.str();
    }


    wxString sanitizedFilename( const wxString& aName, size_t aOrdinal, std::set<wxString>& aUsed )
    {
        wxString stem = aName;

        for( wxUniChar character : wxS( "<>:\"/\\|?*" ) )
            stem.Replace( wxString( character ), wxS( "_" ) );

        stem.Trim( true ).Trim( false );

        if( stem.IsEmpty() )
            stem = wxString::Format( wxS( "pads_sheet_%zu" ), aOrdinal + 1 );

        wxString candidate = stem + wxS( "." ) + FILEEXT::KiCadSchematicFileExtension;
        size_t   suffix = 2;

        while( aUsed.contains( candidate.Lower() ) )
            candidate = wxString::Format( wxS( "%s_%zu.%s" ), stem, suffix++, FILEEXT::KiCadSchematicFileExtension );

        aUsed.insert( candidate.Lower() );
        return candidate;
    }


    struct STAGED_SCHEMATIC
    {
        wxString                                sourcePath;
        SCH_SHEET*                              destinationRoot = nullptr;
        std::unique_ptr<SCH_SCREEN>             replacementScreen;
        std::unique_ptr<SCH_SCREEN>             appendCache;
        EE_RTREE                                appendIndex;
        std::vector<std::unique_ptr<SCH_ITEM>>  appendItems;
        std::unique_ptr<SCH_SCREEN>             topLevelCache;
        EE_RTREE                                topLevelIndex;
        std::vector<std::unique_ptr<SCH_SHEET>> topLevelOwners;
        std::vector<SCH_SHEET*>                 topLevelSheets;
        SCH_SHEET_LIST                          hierarchy;
        std::optional<SCH_SHEET_PATH>           replacementCurrentSheet;
        std::unique_ptr<CONNECTION_GRAPH>       connectionGraph;
        std::unique_ptr<EMBEDDED_FILES>         replacementEmbeddedFiles;
        wxString                                replacementDrawingSheet;
        BUILD_RESULT                            result;

        // Runs across every sheet because a per-sheet restart collides on sheet two
        int nextPowerOrdinal = 1;

        LIBRARY_SYMBOL_VARIANTS librarySymbolVariants;

        struct SIGNAL_UNIT_SOURCE
        {
            const MODEL_PLACEMENT* placement;
            SCH_SYMBOL* symbol;
            wxString reference;
        };

        std::map<PLACEMENT_ID, SIGNAL_UNIT_SOURCE> signalUnitSources;
        std::map<wxString, std::set<PLACEMENT_ID>> physicalReferences;
        // Only names actually emitted as global electrical objects qualify.
        std::set<std::pair<uint32_t, wxString>> signalGlobalAnchors;

        static void ValidateScreen( const SCH_SCREEN* aScreen )
        {
            if( !aScreen )
                THROW_IO_ERROR( wxS( "staged sheet is missing its screen" ) );

            for( SCH_ITEM* item : aScreen->Items().OfType( SCH_SYMBOL_T ) )
            {
                const SCH_SYMBOL* symbol = static_cast<const SCH_SYMBOL*>( item );

                if( !symbol->GetLibSymbolRef() || symbol->GetLibId().GetLibItemName().empty() )
                    THROW_IO_ERROR( wxS( "staged symbol is missing its library link" ) );
            }
        }

        static void ValidateChildSheet( const SCH_SHEET* aSheet, std::set<wxString>& aFilenames )
        {
            if( !aSheet || !aSheet->GetScreen() )
                THROW_IO_ERROR( wxS( "staged child sheet is missing its screen" ) );

            ValidateScreen( aSheet->GetScreen() );

            wxString filename = aSheet->GetField( FIELD_T::SHEET_FILENAME )->GetText();

            if( filename.IsEmpty() || filename.Contains( wxS( "/" ) ) || filename.Contains( wxS( "\\" ) )
                || filename.Contains( wxS( ":" ) ) || filename.Contains( wxS( "*" ) ) )
            {
                THROW_IO_ERROR( wxS( "staged child sheet has an invalid filename" ) );
            }

            if( !aFilenames.insert( filename.Lower() ).second )
                THROW_IO_ERROR( wxS( "staged child sheet filenames are not unique" ) );
        }

        static size_t ValidateSheetTree(
                const SCH_SHEET* aSheet,
                std::set<wxString>& aFilenames )
        {
            ValidateChildSheet( aSheet, aFilenames );

            size_t count = 1;

            for( SCH_ITEM* item :
                 aSheet->GetScreen()->Items().OfType( SCH_SHEET_T ) )
            {
                count += ValidateSheetTree(
                        static_cast<const SCH_SHEET*>( item ),
                        aFilenames );
            }

            return count;
        }


        void Validate( bool aAppending ) const
        {
            if( replacementEmbeddedFiles
                && ( aAppending || replacementDrawingSheet.IsEmpty()
                     || !replacementEmbeddedFiles->HasFile( wxS( "pads_import.kicad_wks" ) ) ) )
            {
                THROW_IO_ERROR( wxS( "embedded worksheet staging is incomplete" ) );
            }

            if( !replacementEmbeddedFiles && !replacementDrawingSheet.IsEmpty() )
                THROW_IO_ERROR( wxS( "worksheet path has no staged embedded file" ) );

            if( topLevelCache )
            {
                if( replacementScreen || appendCache || topLevelOwners.empty()
                    || topLevelOwners.size() != topLevelSheets.size() )
                {
                    THROW_IO_ERROR( wxS( "top-level sheet staging has invalid ownership" ) );
                }

                std::set<wxString> filenames;
                size_t             stagedSheetCount = 0;

                for( const std::unique_ptr<SCH_SHEET>& sheet : topLevelOwners )
                {
                    if( !sheet )
                        THROW_IO_ERROR( wxS( "staged top-level sheet is missing" ) );

                    stagedSheetCount +=
                            ValidateSheetTree( sheet.get(), filenames );
                }

                if( stagedSheetCount != result.counts.sheets )
                {
                    THROW_IO_ERROR(
                            wxS( "staged hierarchy does not represent every source sheet" ) );
                }

                if( hierarchy.size() != result.counts.sheets
                    || !replacementCurrentSheet || !connectionGraph )
                {
                    THROW_IO_ERROR(
                            wxS( "top-level sheet staging has incomplete hierarchy state" ) );
                }

                return;
            }

            if( aAppending && ( replacementScreen || !appendCache ) )
                THROW_IO_ERROR( wxS( "append staging has invalid screen ownership" ) );

            if( !aAppending && ( !destinationRoot || !replacementScreen || !replacementCurrentSheet ) )
                THROW_IO_ERROR( wxS( "replacement staging has no destination root or screen" ) );

            std::set<wxString> filenames;

            if( replacementScreen )
            {
                ValidateScreen( replacementScreen.get() );

                size_t childCount = 0;

                for( SCH_ITEM* item : replacementScreen->Items().OfType( SCH_SHEET_T ) )
                {
                    ValidateChildSheet( static_cast<SCH_SHEET*>( item ), filenames );
                    ++childCount;
                }

                if( result.counts.sheets > 1 && childCount != result.counts.sheets )
                    THROW_IO_ERROR( wxS( "staged replacement hierarchy does not own every source sheet" ) );

                if( result.counts.sheets == 1 && childCount != 0 )
                    THROW_IO_ERROR( wxS( "single-sheet staging unexpectedly contains child sheets" ) );
            }

            size_t appendedSheetCount = 0;

            for( const std::unique_ptr<SCH_ITEM>& item : appendItems )
            {
                if( !item )
                    THROW_IO_ERROR( wxS( "staged schematic contains an empty object" ) );

                if( item->Type() == SCH_SHEET_T )
                {
                    ValidateChildSheet( static_cast<const SCH_SHEET*>( item.get() ), filenames );
                    ++appendedSheetCount;
                }
                else if( item->Type() == SCH_SYMBOL_T )
                {
                    const SCH_SYMBOL* symbol = static_cast<const SCH_SYMBOL*>( item.get() );

                    if( !symbol->GetLibSymbolRef() || symbol->GetLibId().GetLibItemName().empty() )
                        THROW_IO_ERROR( wxS( "staged symbol is missing its library link" ) );
                }
            }

            if( aAppending && result.counts.sheets > 1 && appendedSheetCount != result.counts.sheets )
                THROW_IO_ERROR( wxS( "staged append hierarchy does not own every source sheet" ) );

            if( hierarchy.empty() || !connectionGraph )
                THROW_IO_ERROR( wxS( "staged schematic has incomplete hierarchy state" ) );
        }

        /// Pack the staged schematic into the form SCHEMATIC::AdoptContent() takes.  Everything
        /// this allocates is still owned off to the side, so a throw here changes nothing.
        SCHEMATIC_CONTENT PackContent( SCH_SHEET* aAppendToMe )
        {
            SCHEMATIC_CONTENT content;
            content.hierarchy = std::move( hierarchy );
            content.currentSheet = std::move( replacementCurrentSheet );
            content.connectionGraph = std::move( connectionGraph );

            if( replacementEmbeddedFiles )
            {
                content.embeddedFiles.emplace( std::move( *replacementEmbeddedFiles ) );
                content.drawingSheetFileName = std::move( replacementDrawingSheet );
            }

            if( replacementScreen )
            {
                content.targetSheet = destinationRoot;
                content.screen = std::move( replacementScreen );
            }
            else if( topLevelCache )
            {
                // The virtual root owns the top-level sheets, so it is the target here.
                content.screenItems = std::move( topLevelIndex );
                content.screenLibSymbols = std::move( topLevelCache );
                content.topLevelSheets = std::move( topLevelSheets );

                for( std::unique_ptr<SCH_SHEET>& sheet : topLevelOwners )
                    content.itemOwners.emplace_back( std::move( sheet ) );
            }
            else
            {
                content.targetSheet = aAppendToMe;
                content.preserveNetChains = true;
                content.screenItems = std::move( appendIndex );
                content.screenLibSymbols = std::move( appendCache );
                content.itemOwners = std::move( appendItems );
            }

            return content;
        }

        void Commit( SCHEMATIC* aSchematic, SCH_SHEET* aAppendToMe, const std::function<void()>& aBeforeCommit )
        {
            SCHEMATIC_CONTENT content = PackContent( aAppendToMe );

            if( aBeforeCommit )
                aBeforeCommit();

            aSchematic->AdoptContent( std::move( content ) );
        }
    };


    void collectDispositionDiagnostics( const std::vector<SOURCE_PROPERTY>& aProperties,
                                        std::vector<PARSER_DIAGNOSTIC>&     aDiagnostics )
    {
        for( const SOURCE_PROPERTY& property : aProperties )
        {
            if( property.disposition == PROPERTY_DISPOSITION::EXACT
                || property.disposition == PROPERTY_DISPOSITION::PRESERVED )
                continue;

            aDiagnostics.push_back( MakePropertyDiagnostic(
                    RPT_SEVERITY_WARNING, property,
                    wxString::Format( wxS( "PADS property '%s' retained with %s disposition" ), property.name.text,
                                      property.disposition == PROPERTY_DISPOSITION::APPROXIMATE
                                              ? wxS( "approximate" )
                                              : wxS( "unsupported" ) ) ) );
        }
    }


    void collectPresentationDiagnostics( const MODEL_TEXT_PRESENTATION&  aPresentation,
                                         std::vector<PARSER_DIAGNOSTIC>& aDiagnostics )
    {
        collectDispositionDiagnostics( aPresentation.properties, aDiagnostics );
    }


    void validatePropertyDispositions( const PADS_SCH_MODEL& aModel, std::vector<PARSER_DIAGNOSTIC>& aDiagnostics )
    {
        collectDispositionDiagnostics( aModel.settings.properties, aDiagnostics );

        for( const MODEL_SHEET& sheet : aModel.sheets )
        {
            collectDispositionDiagnostics( sheet.properties, aDiagnostics );

            for( const MODEL_GRAPHIC& graphic : sheet.border )
            {
                collectDispositionDiagnostics( graphic.properties, aDiagnostics );
                collectPresentationDiagnostics( graphic.presentation, aDiagnostics );
            }

            for( const MODEL_FIELD& field : sheet.titleBlockFields )
            {
                collectDispositionDiagnostics( field.properties, aDiagnostics );
                collectPresentationDiagnostics( field.presentation, aDiagnostics );
            }
        }

        for( const MODEL_SYMBOL_DEFINITION& definition : aModel.definitions )
        {
            collectDispositionDiagnostics( definition.properties, aDiagnostics );

            for( const MODEL_GRAPHIC& graphic : definition.graphics )
            {
                collectDispositionDiagnostics( graphic.properties, aDiagnostics );
                collectPresentationDiagnostics( graphic.presentation, aDiagnostics );
            }

            for( const MODEL_PIN_DEFINITION& pin : definition.pins )
            {
                collectDispositionDiagnostics( pin.properties, aDiagnostics );
                collectPresentationDiagnostics( pin.presentation, aDiagnostics );
                collectPresentationDiagnostics( pin.namePresentation, aDiagnostics );
                collectPresentationDiagnostics( pin.numberPresentation, aDiagnostics );
            }

            for( const MODEL_FIELD& field : definition.fields )
            {
                collectDispositionDiagnostics( field.properties, aDiagnostics );
                collectPresentationDiagnostics( field.presentation, aDiagnostics );
            }
        }

        for( const MODEL_PART_TYPE& part : aModel.partTypes )
        {
            collectDispositionDiagnostics( part.properties, aDiagnostics );

            for( const MODEL_GATE& gate : part.gates )
                collectDispositionDiagnostics( gate.properties, aDiagnostics );

            for( const MODEL_FIELD& field : part.fields )
            {
                collectDispositionDiagnostics( field.properties, aDiagnostics );
                collectPresentationDiagnostics( field.presentation, aDiagnostics );
            }
        }

        for( const MODEL_PLACEMENT& placement : aModel.placements )
        {
            collectDispositionDiagnostics( placement.properties, aDiagnostics );

            for( const MODEL_FIELD& field : placement.fields )
            {
                collectDispositionDiagnostics( field.properties, aDiagnostics );
                collectPresentationDiagnostics( field.presentation, aDiagnostics );
            }
        }

        for( const MODEL_NET& net : aModel.nets )
        {
            collectDispositionDiagnostics( net.properties, aDiagnostics );

            for( const MODEL_CONNECTION& connection : net.connections )
            {
                collectDispositionDiagnostics( connection.properties, aDiagnostics );

                for( const MODEL_CONNECTION_ENDPOINT& endpoint : connection.endpoints )
                    collectDispositionDiagnostics( endpoint.properties, aDiagnostics );
            }
        }

        for( const MODEL_BUS& bus : aModel.buses )
        {
            collectDispositionDiagnostics( bus.properties, aDiagnostics );

            for( const MODEL_BUS_ENTRY& entry : bus.entries )
                collectDispositionDiagnostics( entry.properties, aDiagnostics );
        }

        for( const MODEL_LABEL& label : aModel.labels )
        {
            collectDispositionDiagnostics( label.properties, aDiagnostics );
            collectPresentationDiagnostics( label.presentation, aDiagnostics );
        }

        for( const MODEL_JUNCTION& junction : aModel.junctions )
            collectDispositionDiagnostics( junction.properties, aDiagnostics );

        for( const MODEL_TEXT& text : aModel.texts )
        {
            collectDispositionDiagnostics( text.properties, aDiagnostics );
            collectPresentationDiagnostics( text.presentation, aDiagnostics );
        }

        for( const MODEL_PAGE_GRAPHIC& graphic : aModel.graphics )
        {
            collectDispositionDiagnostics( graphic.graphic.properties, aDiagnostics );
            collectPresentationDiagnostics( graphic.graphic.presentation, aDiagnostics );
        }

        for( const MODEL_WORKSHEET& worksheet : aModel.worksheets )
        {
            for( const MODEL_GRAPHIC& graphic : worksheet.graphics )
            {
                collectDispositionDiagnostics( graphic.properties, aDiagnostics );
                collectPresentationDiagnostics( graphic.presentation, aDiagnostics );
            }
        }

        for( const MODEL_EMBEDDED_IMAGE& image : aModel.images )
            collectDispositionDiagnostics( image.properties, aDiagnostics );

        for( const PRESERVED_CONTROLLER_PAYLOAD& payload : aModel.preservedControllerPayloads )
        {
            aDiagnostics.push_back( MakePropertyDiagnostic(
                    RPT_SEVERITY_WARNING, payload.source, wxS( "controller_payload" ), payload.disposition,
                    wxS( "PADS controller payload retained without schematic construction" ) ) );
        }

        std::set<DIAGNOSTIC_PROPERTY_KEY> parserOwnedProperties;

        for( const PARSER_DIAGNOSTIC& diagnostic : aModel.diagnostics )
        {
            if( std::optional key = DiagnosticPropertyKey( diagnostic ) )
                parserOwnedProperties.insert( std::move( *key ) );
        }

        std::erase_if( aDiagnostics,
                       [&]( const PARSER_DIAGNOSTIC& aBuilderDiagnostic )
                       {
                           std::optional key = DiagnosticPropertyKey( aBuilderDiagnostic );
                           return key && parserOwnedProperties.contains( *key );
                       } );
    }


    void stageSheetContent(
            STAGED_SCHEMATIC& aStaged, const MODEL_INDEX& aIndex,
            const MODEL_SHEET& aSourceSheet, SCH_SCREEN* aScreen,
            const SCH_SHEET_PATH& aPath,
            uint16_t aVersion, uint16_t aSubversion,
            const std::set<PLACEMENT_ID>* aMaterializedHierarchyPlacements = nullptr,
            const std::set<const MODEL_LABEL*>* aHierarchicalOffpageLabels = nullptr )
    {
        PAGE_INFO page = pageInfo( aSourceSheet );
        aScreen->SetPageSettings( page );
        applyTitleBlock(
                aScreen, aSourceSheet,
                aVersion, aSubversion,
                aStaged.sourcePath );
        const int pageHeight = page.GetHeightIU( schIUScale.IU_PER_MILS );

        std::set<std::pair<int, int>> connectedPinPoints;
        auto sourceConnected = aIndex.connectedPinPointsBySheet.find( aSourceSheet.id );

        if( sourceConnected != aIndex.connectedPinPointsBySheet.end() )
        {
            for( const auto& [x, y] : sourceConnected->second )
            {
                VECTOR2I point( toIU( x ), pageHeight - toIU( y ) );
                connectedPinPoints.insert( { point.x, point.y } );
            }
        }

        std::set<std::pair<int, int>> noConnectPoints;

        for( const MODEL_PLACEMENT* placement :
             MODEL_INDEX::ForSheet( aIndex.placementsBySheet, aSourceSheet.id ) )
        {
            if( aMaterializedHierarchyPlacements
                && aMaterializedHierarchyPlacements->contains( placement->id ) )
            {
                continue;
            }

            bool hasSignalUnit = false;
            std::unique_ptr<SCH_SYMBOL> symbol =
                    makeSymbol( aStaged.librarySymbolVariants, aIndex, *placement, aPath, pageHeight,
                                aStaged.result.diagnostics, &hasSignalUnit );
            aScreen->Append( symbol.get() );

            const wxString physicalReference = symbol->GetRef( &aPath, false );
            aStaged.physicalReferences[physicalReference].insert( placement->id );

            if( hasSignalUnit )
            {
                aStaged.signalUnitSources.emplace( placement->id,
                        STAGED_SCHEMATIC::SIGNAL_UNIT_SOURCE{
                            placement, symbol.get(), physicalReference } );
            }

            // PADS treats an otherwise unreferenced pin as intentionally unconnected.
            // KiCad requires an explicit marker for the same ERC meaning.
            for( const SCH_PIN* pin : symbol->GetPins( &aPath ) )
            {
                const VECTOR2I position = pin->GetPosition();
                const auto     key = std::make_pair( position.x, position.y );

                if( pin->IsVisible() && !connectedPinPoints.contains( key )
                    && noConnectPoints.insert( key ).second )
                {
                    auto noConnect = std::make_unique<SCH_NO_CONNECT>( position );
                    aScreen->Append( noConnect.get() );
                    noConnect.release();
                }
            }

            symbol.release();
            ++aStaged.result.counts.symbols;
        }

        for( const MODEL_GRAPHIC& graphic : aSourceSheet.border )
        {
            if( graphic.kind == MODEL_GRAPHIC_KIND::TEXT )
            {
                appendPageGraphic( aScreen, graphic, pageHeight, aStaged.result.diagnostics );
                ++aStaged.result.counts.texts;
                continue;
            }

            aStaged.result.counts.graphics +=
                    appendPageGraphic( aScreen, graphic, pageHeight, aStaged.result.diagnostics );
        }

        using SEGMENT_KEY = std::tuple<uint32_t, uint32_t, int64_t, int64_t, int64_t, int64_t>;
        std::set<SEGMENT_KEY> busEntrySegments;
        // PADS_V15_SHARED_BUS_BEGIN
        // A bus alias with the same spelling does not prove shared electrical
        // identity. The source global-net record DOES. A name reused by two
        // distinct source records must not be globalized in KiCad.
        std::map<uint32_t, std::set<SHEET_ID>> v15BusRecordSheets;
        std::map<uint32_t, wxString> v15BusRecordNames;
        std::map<uint32_t, std::vector<wxString>> v15BusRecordMembers;
        std::map<wxString, std::set<uint32_t>> v15BusNameRecords;

        for( const auto& [sourceSheetId, buses] : aIndex.busesBySheet )
        {
            for( const MODEL_BUS* sourceBus : buses )
            {
                if( sourceBus->source.version != 0x000D || !sourceBus->globalNetRecordIndex )
                    continue;

                const uint32_t sourceRecord = *sourceBus->globalNetRecordIndex;
                std::vector<wxString> members;

                for( const SOURCE_STRING& member : sourceBus->declaredMembers )
                    members.push_back( member.text );

                auto [nameIt, inserted] = v15BusRecordNames.try_emplace(
                        sourceRecord, sourceBus->name.text );

                if( !inserted && ( nameIt->second != sourceBus->name.text
                                   || v15BusRecordMembers.at( sourceRecord ) != members ) )
                    THROW_IO_ERROR( FormatParserError( sourceBus->source,
                                    wxS( "shared PADS bus record has inconsistent name/members" ) ) );

                if( inserted )
                    v15BusRecordMembers.emplace( sourceRecord, std::move( members ) );

                v15BusRecordSheets[sourceRecord].insert( sourceSheetId );
                v15BusNameRecords[sourceBus->name.text].insert( sourceRecord );
            }
        }

        std::set<uint32_t> v15SharedBusRecords;

        for( const auto& [sourceRecord, sheets] : v15BusRecordSheets )
        {
            const wxString& name = v15BusRecordNames.at( sourceRecord );

            if( sheets.size() > 1 && v15BusNameRecords.at( name ).size() == 1 )
                v15SharedBusRecords.insert( sourceRecord );
        }

        // Only scalar nets attached to a provably shared bus are localized.
        std::set<NET_ID> v15LocalMemberNets;

        for( const MODEL_BUS* sourceBus :
             MODEL_INDEX::ForSheet( aIndex.busesBySheet, aSourceSheet.id ) )
        {
            if( sourceBus->globalNetRecordIndex
                && v15SharedBusRecords.contains( *sourceBus->globalNetRecordIndex ) )
            {
                for( const MODEL_BUS_ENTRY& entry : sourceBus->entries )
                    v15LocalMemberNets.insert( entry.memberNet.id );
            }
        }
        // PADS_V15_SHARED_BUS_END
        // PADS_V15_BUS_TRACE_BEGIN
        // Diagnostics only: no changes to KiCad bus labels or member-net wiring.
        // Enable with KICAD_PADS_BUS_TRACE=/tmp/pads-bus-trace.log.
        if( const char* tracePath = std::getenv( "KICAD_PADS_BUS_TRACE" ) )
        {
            if( *tracePath )
            {
                if( std::FILE* trace = std::fopen( tracePath, "a" ) )
                {
                    for( const MODEL_BUS* traceBus :
                         MODEL_INDEX::ForSheet( aIndex.busesBySheet, aSourceSheet.id ) )
                    {
                        const bool hasRecord = traceBus->source.version == 0x000D
                                               && traceBus->globalNetRecordIndex.has_value();
                        const uint32_t record = hasRecord ? *traceBus->globalNetRecordIndex : 0;
                        const auto sheetsIt = v15BusRecordSheets.find( record );
                        const auto recordsIt = v15BusNameRecords.find( traceBus->name.text );
                        const size_t nSheets = hasRecord && sheetsIt != v15BusRecordSheets.end()
                                                       ? sheetsIt->second.size() : 0;
                        const size_t nNameRecords = hasRecord
                                                    && recordsIt != v15BusNameRecords.end()
                                                       ? recordsIt->second.size() : 0;
                        const bool isGlobal = hasRecord && v15SharedBusRecords.contains( record );
                        const char* reason = !hasRecord ? "NO_GLOBAL_RECORD_OR_LEGACY"
                                             : nSheets <= 1 ? "SINGLE_SHEET"
                                             : nNameRecords != 1 ? "NAME_COLLISION"
                                             : "SHARED_RECORD";

                        std::fprintf( trace,
                                "PADS_BUS sheet=%d source_bus_rec=%llu name=\"%s\" "
                                "global_rec=%u has_record=%u sheets=%zu name_records=%zu "
                                "members=%zu entries=%zu label=%s reason=%s sheet_ids=",
                                traceBus->source.sheet,
                                static_cast<unsigned long long>( traceBus->source.recordIndex ),
                                traceBus->name.text.ToUTF8().data(),
                                record, static_cast<unsigned>( hasRecord ), nSheets,
                                nNameRecords, traceBus->declaredMembers.size(),
                                traceBus->entries.size(), isGlobal ? "GLOBAL" : "LOCAL", reason );

                        if( hasRecord && sheetsIt != v15BusRecordSheets.end() )
                        {
                            for( const SHEET_ID& sheetId : sheetsIt->second )
                                std::fprintf( trace, "%u,", sheetId.Value() );
                        }

                        std::fprintf( trace, "\n" );
                    }
                    std::fclose( trace );
                }
                else
                {
                    std::fprintf( stderr, "PADS_BUS unable to open trace file: %s\n", tracePath );
                }
            }
        }
        // PADS_V15_BUS_TRACE_END
        // v14: exact bus-entry NETNAMES -> KiCad wire-side position and source connection.
        std::map<const MODEL_LABEL*, VECTOR2I> v14BusLabelAnchors;
        std::map<const MODEL_LABEL*, std::pair<uint32_t, uint32_t>> v14BusLabelConnections;
        std::map<std::pair<uint32_t, uint32_t>, VECTOR2I> v14BusWireAnchors;
        std::set<std::tuple<uint32_t, int64_t, int64_t>> v14BusSidePoints;

        auto segmentKey = []( SHEET_ID aSheet, NET_ID aNet, const SOURCE_POINT& aStart, const SOURCE_POINT& aEnd )
        {
            if( std::tie( aStart.x, aStart.y ) <= std::tie( aEnd.x, aEnd.y ) )
                return SEGMENT_KEY( aSheet.Value(), aNet.Value(), aStart.x, aStart.y, aEnd.x, aEnd.y );

            return SEGMENT_KEY( aSheet.Value(), aNet.Value(), aEnd.x, aEnd.y, aStart.x, aStart.y );
        };

        // Avoid duplicate alias definitions for multiple bus segments on one sheet.
        std::map<wxString, std::vector<wxString>> busAliasesOnSheet;

        for( const MODEL_BUS* bus : MODEL_INDEX::ForSheet( aIndex.busesBySheet, aSourceSheet.id ) )
        {
            if( bus->vertices.size() < 2 )
                THROW_IO_ERROR( FormatParserError( bus->source, wxS( "bus has inconsistent geometry" ) ) );

            // PADS BUSANGLE is a linear corner setback.  The binary parser
            // converts the source mil value to MODEL half-mil coordinates.
            const int64_t padsBusCornerOffset =
                    aSourceSheet.defaultBusCornerOffset;

            std::vector<SOURCE_POINT> renderedBusVertices;
            renderedBusVertices.reserve( bus->vertices.size() * 2 );
            renderedBusVertices.push_back( bus->vertices.front() );

            for( size_t vertex = 1;
                 vertex + 1 < bus->vertices.size();
                 ++vertex )
            {
                const SOURCE_POINT& previous =
                        bus->vertices[vertex - 1];
                const SOURCE_POINT& corner =
                        bus->vertices[vertex];
                const SOURCE_POINT& next =
                        bus->vertices[vertex + 1];

                const int64_t inX = corner.x - previous.x;
                const int64_t inY = corner.y - previous.y;
                const int64_t outX = next.x - corner.x;
                const int64_t outY = next.y - corner.y;

                const bool incomingHorizontal =
                        inY == 0 && inX != 0;
                const bool incomingVertical =
                        inX == 0 && inY != 0;
                const bool outgoingHorizontal =
                        outY == 0 && outX != 0;
                const bool outgoingVertical =
                        outX == 0 && outY != 0;

                const bool rightAngle =
                        ( incomingHorizontal && outgoingVertical )
                        || ( incomingVertical && outgoingHorizontal );

                if( !rightAngle )
                {
                    renderedBusVertices.push_back( corner );
                    continue;
                }

                const int64_t incomingLength =
                        std::abs( inX ) + std::abs( inY );
                const int64_t outgoingLength =
                        std::abs( outX ) + std::abs( outY );

                // Never consume more than half of either adjacent segment.
                const int64_t offset =
                        std::min(
                                padsBusCornerOffset,
                                std::min(
                                        incomingLength / 2,
                                        outgoingLength / 2 ) );

                if( offset <= 0 )
                {
                    renderedBusVertices.push_back( corner );
                    continue;
                }

                const auto sign = []( int64_t aValue ) -> int64_t
                {
                    return ( aValue > 0 ) - ( aValue < 0 );
                };

                SOURCE_POINT before = corner;
                SOURCE_POINT after = corner;

                before.x -= sign( inX ) * offset;
                before.y -= sign( inY ) * offset;

                after.x += sign( outX ) * offset;
                after.y += sign( outY ) * offset;

                renderedBusVertices.push_back( before );
                renderedBusVertices.push_back( after );
            }

            renderedBusVertices.push_back( bus->vertices.back() );

            for( size_t vertex = 1;
                 vertex < renderedBusVertices.size();
                 ++vertex )
            {
                auto line = std::make_unique<SCH_LINE>(
                        pagePoint(
                                renderedBusVertices[vertex - 1],
                                pageHeight ),
                        LAYER_BUS );

                line->SetEndPoint(
                        pagePoint(
                                renderedBusVertices[vertex],
                                pageHeight ) );

                line->SetStroke(
                        STROKE_PARAMS(
                                toIU( aSourceSheet.defaultBusWidth ),
                                LINE_STYLE::SOLID ) );

                aScreen->Append( line.get() );
                line.release();
                ++aStaged.result.counts.buses;
            }

            wxString busLabel = bus->name.text;

            if( !bus->declaredMembers.empty() )
            {
                // A group bus is labelled {ALIAS}, not ALIAS{all members}.
                // KiCad's alias definition carries the original PADS list.
                std::vector<wxString> members;
                members.reserve( bus->declaredMembers.size() );

                for( const SOURCE_STRING& member : bus->declaredMembers )
                    members.push_back( member.text );

                auto [existing, inserted] = busAliasesOnSheet.emplace( bus->name.text, members );

                if( !inserted && existing->second != members )
                    THROW_IO_ERROR( FormatParserError( bus->source,
                                    wxS( "PADS bus alias has inconsistent members on this sheet" ) ) );

                if( inserted )
                {
                    // Aliases are schematic-wide, not just sheet-local.
                    auto existingAlias = aScreen->Schematic()->GetBusAlias( bus->name.text );

                    if( existingAlias && existingAlias->Members() != members )
                        THROW_IO_ERROR( FormatParserError( bus->source,
                                        wxS( "PADS bus alias conflicts with an existing definition" ) ) );

                    if( !existingAlias )
                    {
                        auto alias = std::make_shared<BUS_ALIAS>();
                        alias->SetName( bus->name.text );
                        alias->SetMembers( members );
                        aScreen->AddBusAlias( alias );
                    }
                }

                busLabel = wxS( "{" ) + bus->name.text + wxS( "}" );
            }

            const bool hasExplicitBusNetName =
                    std::ranges::any_of(
                            MODEL_INDEX::ForSheet(
                                    aIndex.labelsBySheet,
                                    aSourceSheet.id ),
                            [&]( const MODEL_LABEL* aLabel )
                            {
                                return aLabel->kind
                                               == MODEL_LABEL_KIND::BUS
                                       && aLabel->netNameBusRecordIndex
                                       && *aLabel->netNameBusRecordIndex
                                                  == bus->source.recordIndex;
                            } );

            /*
             * A legacy BUS may be materialized before its NETNAME chain has
             * established a source bus name.  Draw its geometry, but never
             * fabricate an empty KiCad bus label.
             */
            if( !busLabel.IsEmpty()
                && !hasExplicitBusNetName )
            {
                auto label = std::make_unique<SCH_LABEL>(
                        pagePoint(
                                bus->vertices.front(),
                                pageHeight ),
                        busLabel );

                aScreen->Append( label.get() );
                label.release();

                ++aStaged.result.counts.labels;
            }

            for( const MODEL_BUS_ENTRY& entry : bus->entries )
            {
                auto ownerNet = aIndex.netsById.find( entry.memberNet.id );

                if( ownerNet == aIndex.netsById.end() )
                    THROW_IO_ERROR( FormatParserError( entry.memberNet.source,
                                                       wxS( "resolved bus-entry net is missing during staging" ) ) );

                // Prefer the explicit connection owner recorded by PADS. Several
                // distinct bus entries can legitimately share both net and point.
                // A search by net/coordinates alone is ambiguous in that case.
                SOURCE_POINT adjacentPoint = entry.position;

                if( entry.connectionRecordIndex )
                {
                    const auto& connections = ownerNet->second->connections;
                    auto connection = std::ranges::find_if(
                            connections,
                            [&]( const MODEL_CONNECTION& aConnection )
                            {
                                return aConnection.source.recordIndex == *entry.connectionRecordIndex;
                            } );

                    if( connection == connections.end() )
                        THROW_IO_ERROR( FormatParserError( entry.source,
                                        wxS( "bus-entry connection handle does not belong to member net" ) ) );

                    const auto& vertices = connection->vertices;

                    if( vertices.size() < 2 )
                        THROW_IO_ERROR( FormatParserError( entry.source,
                                        wxS( "bus-entry connection has insufficient vertices" ) ) );

                    const bool atFirst = vertices.front().x == entry.position.x
                                         && vertices.front().y == entry.position.y;
                    const bool atLast = vertices.back().x == entry.position.x
                                        && vertices.back().y == entry.position.y;

                    if( atFirst == atLast )
                        THROW_IO_ERROR( FormatParserError( entry.source,
                                        wxS( "bus-entry connection endpoint does not identify a unique side" ) ) );

                    adjacentPoint = atFirst ? vertices[1] : vertices[vertices.size() - 2];

                    if( adjacentPoint.x == entry.position.x && adjacentPoint.y == entry.position.y )
                        THROW_IO_ERROR( FormatParserError( entry.source,
                                        wxS( "bus-entry connection has degenerate adjacent segment" ) ) );
                }
                else
                {
                    // Keep compatibility for models not decoded from PADS binary.
                    auto adjacency = aIndex.endpointAdjacency.find(
                            { entry.memberNet.id.Value(), entry.position.x, entry.position.y } );

                    if( adjacency == aIndex.endpointAdjacency.end() )
                        THROW_IO_ERROR( FormatParserError( entry.source,
                                        wxS( "bus-entry geometry is unresolved" ) ) );

                    if( adjacency->second.size() != 1 )
                        THROW_IO_ERROR( FormatParserError( entry.source,
                                        wxS( "bus-entry geometry is ambiguous" ) ) );

                    adjacentPoint = adjacency->second.front();
                }

                // PADS stores the logical wire/bus intersection at
                // entry.position.  The visible ripper is generated from
                // BUSANGLE while the member wire itself approaches the bus
                // perpendicularly.
                //
                // PADS convention:
                //   horizontal member wire -> ripper bends UP
                //   vertical member wire   -> ripper bends RIGHT
                //
                // Work in PADS/MODEL coordinates here; pagePoint() performs
                // the Y-axis conversion to KiCad coordinates afterwards.
                const int64_t wireDx =
                        adjacentPoint.x - entry.position.x;
                const int64_t wireDy =
                        adjacentPoint.y - entry.position.y;

                const bool wireHorizontal =
                        wireDy == 0 && wireDx != 0;
                const bool wireVertical =
                        wireDx == 0 && wireDy != 0;

                if( !wireHorizontal && !wireVertical )
                {
                    THROW_IO_ERROR(
                            FormatParserError(
                                    entry.source,
                                    wxS( "PADS bus-entry member wire is not "
                                         "orthogonal at the bus" ) ) );
                }

                bool    foundPerpendicularBusSegment = false;
                int64_t busAvailable = 0;

                for( size_t segment = 1;
                     segment < bus->vertices.size();
                     ++segment )
                {
                    const SOURCE_POINT& a =
                            bus->vertices[segment - 1];
                    const SOURCE_POINT& b =
                            bus->vertices[segment];

                    if( wireHorizontal )
                    {
                        // Horizontal member wire requires a vertical bus.
                        const bool containsEntry =
                                a.x == b.x
                                && entry.position.x == a.x
                                && entry.position.y >= std::min( a.y, b.y )
                                && entry.position.y <= std::max( a.y, b.y );

                        if( containsEntry )
                        {
                            foundPerpendicularBusSegment = true;

                            // Horizontal net -> PADS ripper goes UP.
                            busAvailable =
                                    std::max(
                                            busAvailable,
                                            std::max( a.y, b.y )
                                                    - entry.position.y );
                        }
                    }
                    else
                    {
                        // Vertical member wire requires a horizontal bus.
                        const bool containsEntry =
                                a.y == b.y
                                && entry.position.y == a.y
                                && entry.position.x >= std::min( a.x, b.x )
                                && entry.position.x <= std::max( a.x, b.x );

                        if( containsEntry )
                        {
                            foundPerpendicularBusSegment = true;

                            // Vertical net -> PADS ripper goes RIGHT.
                            busAvailable =
                                    std::max(
                                            busAvailable,
                                            std::max( a.x, b.x )
                                                    - entry.position.x );
                        }
                    }
                }

                if( !foundPerpendicularBusSegment )
                {
                    THROW_IO_ERROR(
                            FormatParserError(
                                    entry.source,
                                    wxS( "PADS bus-entry does not lie on a "
                                         "perpendicular bus segment" ) ) );
                }

                if( busAvailable <= 0 )
                {
                    THROW_IO_ERROR(
                            FormatParserError(
                                    entry.source,
                                    wxS( "PADS bus-entry has no room in its "
                                         "canonical UP/RIGHT ripper direction" ) ) );
                }

                const int64_t wireAvailable =
                        std::abs( wireDx ) + std::abs( wireDy );

                const int64_t offset =
                        std::min(
                                aSourceSheet.defaultBusCornerOffset,
                                std::min(
                                        wireAvailable,
                                        busAvailable ) );

                if( offset <= 0 )
                {
                    THROW_IO_ERROR(
                            FormatParserError(
                                    entry.source,
                                    wxS( "PADS bus-entry has zero BUSANGLE "
                                         "ripper extent" ) ) );
                }

                const auto sign = []( int64_t aValue ) -> int64_t
                {
                    return ( aValue > 0 ) - ( aValue < 0 );
                };

                SOURCE_POINT busAnchor = entry.position;
                SOURCE_POINT wireAnchor = entry.position;

                if( wireHorizontal )
                {
                    // Wire retreats toward its first authored vertex.
                    wireAnchor.x += sign( wireDx ) * offset;

                    // PADS horizontal-net convention: UP.
                    busAnchor.y += offset;
                }
                else
                {
                    // Wire retreats toward its first authored vertex.
                    wireAnchor.y += sign( wireDy ) * offset;

                    // PADS vertical-net convention: RIGHT.
                    busAnchor.x += offset;
                }

                const VECTOR2I start =
                        pagePoint( busAnchor, pageHeight );

                const VECTOR2I entryEnd =
                        pagePoint( wireAnchor, pageHeight );

                const VECTOR2I end =
                        pagePoint( adjacentPoint, pageHeight );

                auto entryItem =
                        std::make_unique<SCH_BUS_WIRE_ENTRY>( start );

                entryItem->SetSize( entryEnd - start );
                aScreen->Append( entryItem.get() );
                entryItem.release();

                if( entryEnd != end )
                {
                    auto wire =
                            std::make_unique<SCH_LINE>(
                                    entryEnd, LAYER_WIRE );

                    wire->SetEndPoint( end );
                    wire->SetStroke(
                            STROKE_PARAMS(
                                    0, LINE_STYLE::SOLID ) );

                    aScreen->Append( wire.get() );
                    wire.release();
                    ++aStaged.result.counts.wires;
                }

                // PADS_V14_BUS_ENTRY_LABEL_ANCHOR: a bus-entry is graphics, not a
                // scalar-net identifier. The continuation wire begins at entryEnd.
                v14BusSidePoints.insert( { entry.memberNet.id.Value(),
                                           entry.position.x, entry.position.y } );

                if( entry.connectionRecordIndex )
                {
                    const auto connectionKey =
                            std::make_pair( entry.memberNet.id.Value(), *entry.connectionRecordIndex );

                    // A separate wire exists only when the bus-entry consumes
                    // less than the first PADS segment. Otherwise leave the
                    // authored label at its next source vertex.
                    if( entryEnd != end )
                        v14BusWireAnchors.try_emplace( connectionKey, entryEnd );

                    for( const MODEL_LABEL* sourceLabel :
                         MODEL_INDEX::ForSheet( aIndex.labelsBySheet, aSourceSheet.id ) )
                    {
                        if( !sourceLabel->netNameBusEntryRecordIndex
                            || *sourceLabel->netNameBusEntryRecordIndex != entry.source.recordIndex )
                        {
                            continue;
                        }

                        if( sourceLabel->text.text != ownerNet->second->name.text
                            || sourceLabel->position.x != adjacentPoint.x
                            || sourceLabel->position.y != adjacentPoint.y )
                        {
                            THROW_IO_ERROR( FormatParserError( sourceLabel->source,
                                            wxS( "NETNAMES bus-entry source/connection mismatch" ) ) );
                        }

                        const VECTOR2I actualWireAnchor = entryEnd != end ? entryEnd : end;

                        if( !v14BusLabelAnchors.emplace( sourceLabel, actualWireAnchor ).second
                            || !v14BusLabelConnections.emplace( sourceLabel, connectionKey ).second )
                        {
                            THROW_IO_ERROR( FormatParserError( sourceLabel->source,
                                            wxS( "NETNAMES bus-entry has duplicate ownership" ) ) );
                        }
                    }
                }

                busEntrySegments.insert(
                        segmentKey( aSourceSheet.id, entry.memberNet.id, entry.position, adjacentPoint ) );
                ++aStaged.result.counts.busEntries;
            }
        }

        for( const MODEL_NET* net : MODEL_INDEX::ForSheet( aIndex.netsBySheet, aSourceSheet.id ) )
        {
            /*
             * Electrical-island grouping operates entirely on the normalized
             * MODEL_CONNECTION geometry; it does not depend on a later-format
             * binary record layout.
             *
             * Use it for v0006 as well as v000D so one synthetic connectivity
             * fallback is emitted per proven electrical island instead of one
             * per source CONNECTION record.
             *
             * Keep v0009 on its historical behavior.
             */
            const bool v14UseIslands =
                    aSourceSheet.source.version == 0x0006
                    || aSourceSheet.source.version == 0x000D;
            std::vector<size_t> v14Parent( net->connections.size() );

            for( size_t i = 0; i < v14Parent.size(); ++i )
                v14Parent[i] = i;

            auto v14FindRoot = [&]( size_t index )
            {
                while( v14Parent[index] != index )
                {
                    v14Parent[index] = v14Parent[v14Parent[index]];
                    index = v14Parent[index];
                }

                return index;
            };

            std::set<size_t> v14GroupsWithLabels;
            std::set<size_t> v14EmittedGroupLabels;
            std::set<size_t> v14IslandRoots;
            std::set<size_t> v14HierarchyTerminalGroups;

            if( v14UseIslands )
            {
                if( aSourceSheet.source.version == 0x000D )
                {
                    /*
                     * V000D electrical topology is defined by native endpoint
                     * identity, not coordinate equality.  Distinct terminals
                     * may legitimately occupy the same point.
                     *
                     * A MODEL_CONNECTION is itself a native graph edge.
                     * Merge connection records only when they share one
                     * decoded native endpoint identity.  This also preserves
                     * wholly degenerate CONNECTIONs as real graph bridges.
                     */
                    using ENDPOINT_KEY =
                            std::tuple<int, uint32_t, uint32_t>;

                    std::map<ENDPOINT_KEY, size_t> endpointOwners;

                    for( size_t i = 0;
                         i < net->connections.size();
                         ++i )
                    {
                        const MODEL_CONNECTION& connection =
                                net->connections[i];

                        for( const MODEL_CONNECTION_ENDPOINT& endpoint :
                             connection.endpoints )
                        {
                            std::optional<ENDPOINT_KEY> key;

                            if( endpoint.kind
                                    == MODEL_ENDPOINT_KIND::PIN
                                && endpoint.placement
                                && endpoint.pin )
                            {
                                key = ENDPOINT_KEY{
                                    0,
                                    endpoint.placement->id.Value(),
                                    endpoint.pin->id.Value()
                                };
                            }
                            else
                            {
                                auto rawProperty =
                                        std::ranges::find_if(
                                                endpoint.properties,
                                                []( const SOURCE_PROPERTY& property )
                                                {
                                                    return property.name.text
                                                           == wxS( "raw_endpoint_handle" );
                                                } );

                                if( rawProperty
                                    != endpoint.properties.end() )
                                {
                                    unsigned long raw = 0;

                                    if( !rawProperty->value.text.ToULong(
                                                &raw ) )
                                    {
                                        THROW_IO_ERROR(
                                                FormatParserError(
                                                        endpoint.source,
                                                        wxS( "V000D native endpoint handle is invalid" ) ) );
                                    }

                                    key = ENDPOINT_KEY{
                                        1,
                                        static_cast<uint32_t>( raw ),
                                        0
                                    };
                                }
                            }

                            if( !key )
                            {
                                THROW_IO_ERROR(
                                        FormatParserError(
                                                endpoint.source,
                                                wxS( "V000D connection endpoint lacks native identity" ) ) );
                            }

                            auto [previous, inserted] =
                                    endpointOwners.emplace(
                                            *key,
                                            i );

                            if( !inserted )
                            {
                                v14Parent[v14FindRoot( i )] =
                                        v14FindRoot(
                                                previous->second );
                            }
                        }
                    }
                }
                else
                {
                    // Legacy v6 behavior: connectivity is still reconstructed
                    // from proven shared source vertices.
                    std::map<std::pair<int64_t, int64_t>, size_t>
                            pointOwners;

                    for( size_t i = 0;
                         i < net->connections.size();
                         ++i )
                    {
                        for( const SOURCE_POINT& point :
                             net->connections[i].vertices )
                        {
                            if( v14BusSidePoints.contains(
                                    { net->id.Value(),
                                      point.x,
                                      point.y } ) )
                            {
                                continue;
                            }

                            auto [previous, inserted] =
                                    pointOwners.emplace(
                                            std::make_pair(
                                                    point.x,
                                                    point.y ),
                                            i );

                            if( !inserted )
                            {
                                v14Parent[v14FindRoot( i )] =
                                        v14FindRoot(
                                                previous->second );
                            }
                        }
                    }
                }

                /*
                 * Record the final electrical islands and identify islands
                 * which already expose this net through a materialized native
                 * KiCad hierarchy terminal.
                 *
                 * A hierarchy terminal does NOT by itself make a fallback
                 * unnecessary when the PADS net owns several disjoint islands:
                 * MICRO_N7 is the reference case.  Its two parent islands need
                 * the same global label name to remain electrically joined.
                 */
                for( size_t i = 0; i < net->connections.size(); ++i )
                {
                    const size_t root = v14FindRoot( i );
                    v14IslandRoots.insert( root );

                    if( !aMaterializedHierarchyPlacements )
                        continue;

                    const bool hasHierarchyTerminal =
                            std::ranges::any_of(
                                    net->connections[i].endpoints,
                                    [&]( const MODEL_CONNECTION_ENDPOINT& endpoint )
                                    {
                                        return endpoint.kind == MODEL_ENDPOINT_KIND::PIN
                                               && endpoint.placement
                                               && aMaterializedHierarchyPlacements->contains(
                                                       endpoint.placement->id );
                                    } );

                    if( hasHierarchyTerminal )
                        v14HierarchyTerminalGroups.insert( root );
                }

                // A visible PADS label on any wire in the island makes the
                // synthetic fallback unnecessary for the entire island.
                for( size_t i = 0; i < net->connections.size(); ++i )
                {
                    const MODEL_CONNECTION& candidateConnection = net->connections[i];
                    const bool hasActualLabel = std::ranges::any_of(
                            MODEL_INDEX::ForSheet( aIndex.labelsBySheet, aSourceSheet.id ),
                            [&]( const MODEL_LABEL* label )
                            {
                                if( ( label->kind != MODEL_LABEL_KIND::GLOBAL
                                      && label->kind != MODEL_LABEL_KIND::POWER
                                      && label->kind != MODEL_LABEL_KIND::GROUND )
                                    || label->text.text != net->name.text )
                                {
                                    return false;
                                }

                                // Exact PADS connection ownership wins over
                                // coincidences at the bus edge.
                                if( label->netNameBusEntryRecordIndex )
                                {
                                    auto owner = v14BusLabelConnections.find( label );
                                    return owner != v14BusLabelConnections.end()
                                           && owner->second.first == net->id.Value()
                                           && owner->second.second
                                                      == static_cast<uint32_t>( candidateConnection.source.recordIndex );
                                }

                                auto atLabel = [&]( const SOURCE_POINT& point )
                                {
                                    return label->position.x == point.x
                                           && label->position.y == point.y;
                                };

                                return std::ranges::any_of( candidateConnection.vertices, atLabel )
                                       || std::ranges::any_of(
                                               candidateConnection.endpoints,
                                               [&]( const MODEL_CONNECTION_ENDPOINT& endpoint )
                                               {
                                                   return atLabel( endpoint.point );
                                               } );
                            } );

                    if( hasActualLabel )
                        v14GroupsWithLabels.insert( v14FindRoot( i ) );
                }
            }
            // PADS_V14_ELECTRICAL_ISLANDS_END

            for( const MODEL_CONNECTION& connection : net->connections )
            {
                if( connection.vertices.size() < 2 )
                    THROW_IO_ERROR(
                            FormatParserError( connection.source, wxS( "connection has inconsistent geometry" ) ) );

                for( size_t vertex = 1; vertex < connection.vertices.size(); ++vertex )
                {
                    if( busEntrySegments.contains( segmentKey( aSourceSheet.id, net->id,
                                                               connection.vertices[vertex - 1],
                                                               connection.vertices[vertex] ) ) )
                    {
                        continue;
                    }

                    auto line = std::make_unique<SCH_LINE>( pagePoint( connection.vertices[vertex - 1], pageHeight ),
                                                            LAYER_WIRE );
                    line->SetEndPoint( pagePoint( connection.vertices[vertex], pageHeight ) );
                    line->SetStroke( STROKE_PARAMS( 0, LINE_STYLE::SOLID ) );
                    aScreen->Append( line.get() );
                    line.release();
                    ++aStaged.result.counts.wires;
                }

                SOURCE_POINT labelPoint = connection.vertices.front();
                auto         pinEndpoint = std::ranges::find( connection.endpoints, MODEL_ENDPOINT_KIND::PIN,
                                                              &MODEL_CONNECTION_ENDPOINT::kind );

                if( pinEndpoint != connection.endpoints.end() )
                    labelPoint = pinEndpoint->point;
                else if( connection.vertices.size() >= 2
                         && busEntrySegments.contains( segmentKey( aSourceSheet.id, net->id, connection.vertices[0],
                                                                   connection.vertices[1] ) ) )
                    labelPoint = connection.vertices[1];

                // v14: choose a real wire-side point instead of a resistor pin
                // when possible. This does not alter wire geometry or net IDs.
                VECTOR2I v14FallbackPoint = pagePoint( labelPoint, pageHeight );

                if( v14UseIslands )
                {
                    auto preferred = v14BusWireAnchors.find(
                            { net->id.Value(), static_cast<uint32_t>( connection.source.recordIndex ) } );

                    if( preferred != v14BusWireAnchors.end() )
                    {
                        v14FallbackPoint = preferred->second;
                    }
                    else
                    {
                        for( const SOURCE_POINT& vertex : connection.vertices )
                        {
                            if( v14BusSidePoints.contains(
                                    { net->id.Value(), vertex.x, vertex.y } ) )
                            {
                                continue;
                            }

                            const VECTOR2I candidate = pagePoint( vertex, pageHeight );

                            if( !connectedPinPoints.contains( { candidate.x, candidate.y } ) )
                            {
                                v14FallbackPoint = candidate;
                                break;
                            }
                        }
                    }
                }

                // Suppress the synthetic net-name label when this connection already
                // terminates on an explicit PADS label.  The fallback label point is
                // intentionally biased toward a pin endpoint, while an off-page/global
                // label normally lives at the opposite end of the same connection.
                // Comparing only against labelPoint therefore duplicates the source
                // label with a tiny default bidirectional SCH_GLOBALLABEL at the pin.
                const bool hasSourceLabel = std::ranges::any_of(
                        MODEL_INDEX::ForSheet( aIndex.labelsBySheet, aSourceSheet.id ),
                        [&]( const MODEL_LABEL* aLabel )
                        {
                            if( ( aLabel->kind != MODEL_LABEL_KIND::GLOBAL
                                  && aLabel->kind != MODEL_LABEL_KIND::POWER
                                  && aLabel->kind != MODEL_LABEL_KIND::GROUND )
                                || aLabel->text.text != net->name.text )
                            {
                                return false;
                            }

                            return std::ranges::any_of(
                                    connection.vertices,
                                    [&]( const SOURCE_POINT& aPoint )
                                    {
                                        return aLabel->position.x == aPoint.x
                                               && aLabel->position.y == aPoint.y;
                                    } );
                        } );

                // PADS_NETNAMES_V13_BEGIN: suppress hidden fallback only for a real wire label
                // NETNAMES labels are anchored on pin endpoints or on the first wire
                // vertex after a bus entry, which may differ from labelPoint.
                // Only suppress the invisible connectivity fallback for the SAME
                // electrical connection; other disjoint connections retain it.
                const bool hasNetnamesElectricalLabel = std::ranges::any_of(
                        MODEL_INDEX::ForSheet( aIndex.labelsBySheet, aSourceSheet.id ),
                        [&]( const MODEL_LABEL* aLabel )
                        {
                            if( ( aLabel->kind != MODEL_LABEL_KIND::GLOBAL
                                  && aLabel->kind != MODEL_LABEL_KIND::POWER
                                  && aLabel->kind != MODEL_LABEL_KIND::GROUND )
                                || aLabel->text.text != net->name.text )
                            {
                                return false;
                            }

                            const auto atLabel = [&]( const SOURCE_POINT& aPoint )
                            {
                                return aLabel->position.x == aPoint.x
                                       && aLabel->position.y == aPoint.y;
                            };

                            return std::ranges::any_of( connection.vertices, atLabel )
                                   || std::ranges::any_of(
                                              connection.endpoints,
                                              [&]( const MODEL_CONNECTION_ENDPOINT& aEndpoint )
                                              {
                                                  return atLabel( aEndpoint.point );
                                              } );
                        } );
                // PADS_NETNAMES_V13_END

                const size_t connectionIndex =
                        static_cast<size_t>(
                                &connection - net->connections.data() );

                const size_t islandRoot =
                        v14UseIslands
                                ? v14FindRoot( connectionIndex )
                                : connectionIndex;

                /*
                 * A synthetic fallback has two jobs:
                 *
                 *  1. join otherwise-disjoint PADS electrical islands carrying
                 *     the same global-net identity;
                 *  2. preserve an explicit PADS net name when no real KiCad
                 *     label or native hierarchical interface supplies it.
                 *
                 * It is redundant when v0x000D proves that the net is a single
                 * electrical island AND either:
                 *
                 *  - PADS itself marked the net name automatic (0x0040), or
                 *  - the island already reaches a materialized SCH_SHEET_PIN.
                 *
                 * Do not apply this to local bus-member fallbacks: those labels
                 * have separate bus-member naming semantics.
                 *
                 * In particular, do not key this decision from StartsWith("$$$").
                 */
                const bool suppressRedundantFallback =
                        v14UseIslands
                        && v14IslandRoots.size() == 1
                        && !v15LocalMemberNets.contains( net->id )
                        && ( net->automaticName
                             || v14HierarchyTerminalGroups.contains(
                                     islandRoot ) );

                // Emit only once for each explicitly proven electrical island.
                // The exact original per-connection behavior remains for v0x0009.
                if( !suppressRedundantFallback
                    && !hasSourceLabel
                    && !hasNetnamesElectricalLabel
                    && ( !v14UseIslands
                         || ( !v14GroupsWithLabels.contains( islandRoot )
                              && v14EmittedGroupLabels.insert(
                                      islandRoot ).second ) ) )
                {
                    // PADS_V15_LOCAL_MEMBER_FALLBACK: global bus labels
                    // carry shared member nets between sheets. Other nets keep
                    // the conservative global fallback until netlist verification.
                    std::unique_ptr<SCH_ITEM> label;

                    if( v15LocalMemberNets.contains( net->id ) )
                    {
                        auto localLabel = std::make_unique<SCH_LABEL>(
                                v14FallbackPoint, net->name.text );
                        localLabel->SetTextSize( VECTOR2I( 1, 1 ) );
                        label = std::move( localLabel );
                    }
                    else
                    {
                        auto globalLabel = std::make_unique<SCH_GLOBALLABEL>(
                                v14FallbackPoint, net->name.text );
                        globalLabel->SetTextSize( VECTOR2I( 1, 1 ) );
                        if( net->globalNetRecordIndex )
                            aStaged.signalGlobalAnchors.emplace( *net->globalNetRecordIndex,
                                                                 net->name.text );
                        label = std::move( globalLabel );
                    }
                    aScreen->Append( label.get() );
                    label.release();
                }
            }
        }

        for( const MODEL_JUNCTION* junction : MODEL_INDEX::ForSheet( aIndex.junctionsBySheet, aSourceSheet.id ) )
        {
            auto item = std::make_unique<SCH_JUNCTION>( pagePoint( junction->position, pageHeight ) );
            aScreen->Append( item.get() );
            item.release();
            ++aStaged.result.counts.junctions;
        }

        for( const MODEL_LABEL* labelPointer : MODEL_INDEX::ForSheet( aIndex.labelsBySheet, aSourceSheet.id ) )
        {
            const MODEL_LABEL& label = *labelPointer;
            const auto v14Relocated = v14BusLabelAnchors.find( labelPointer );
            const VECTOR2I v14LabelPosition = v14Relocated == v14BusLabelAnchors.end()
                                                ? pagePoint( label.position, pageHeight )
                                                : v14Relocated->second;

            const bool hierarchicalOffpage =
                    aHierarchicalOffpageLabels
                    && aHierarchicalOffpageLabels->contains( labelPointer );

            std::unique_ptr<SCH_ITEM> item;

            switch( label.kind )
            {
            case MODEL_LABEL_KIND::LOCAL:
            case MODEL_LABEL_KIND::BUS:
                item = std::make_unique<SCH_LABEL>( pagePoint( label.position, pageHeight ), label.text.text );
                break;

            case MODEL_LABEL_KIND::GLOBAL:
            {
                if( hierarchicalOffpage )
                {
                    auto hierarchicalLabel =
                            std::make_unique<SCH_HIERLABEL>(
                                    v14LabelPosition,
                                    label.text.text );

                    hierarchicalLabel->SetShape(
                            LABEL_FLAG_SHAPE::L_UNSPECIFIED );

                    item = std::move( hierarchicalLabel );
                }
                else if( label.netNameBusEntryRecordIndex
                         || ( label.netNameMemberNetId
                              && v15LocalMemberNets.contains(
                                      *label.netNameMemberNetId ) ) )
                {
                    // NETNAMES attached to a PADS bus entry is a normal
                    // member-net label, not an off-page/global label.
                    item = std::make_unique<SCH_LABEL>(
                            v14LabelPosition, label.text.text );
                }
                else
                {
                    auto globalLabel =
                            std::make_unique<SCH_GLOBALLABEL>(
                                    v14LabelPosition,
                                    label.text.text );

                    globalLabel->SetShape(
                            LABEL_FLAG_SHAPE::L_UNSPECIFIED );

                    item = std::move( globalLabel );
                }

                break;
            }

            case MODEL_LABEL_KIND::HIERARCHICAL:
                item = std::make_unique<SCH_HIERLABEL>( pagePoint( label.position, pageHeight ), label.text.text );
                break;

            case MODEL_LABEL_KIND::GROUND:
            case MODEL_LABEL_KIND::POWER:
                item = makePowerSymbol(
                        label,
                        ( label.source.version == 0x0006
                          || label.source.version == 0x0007
                          || label.source.version == 0x0009 )
                                && label.definition.id.IsValid()
                                ? &definitionById( aIndex, label.definition.id )
                                : nullptr,
                        aPath, pageHeight,
                        aStaged.nextPowerOrdinal++,
                        aStaged.result.diagnostics );
                ++aStaged.result.counts.symbols;
                break;

            case MODEL_LABEL_KIND::UNSUPPORTED:
            {
                auto property =
                        std::ranges::find_if( label.properties,
                                              []( const SOURCE_PROPERTY& aProperty )
                                              {
                                                  return aProperty.name.text == wxS( "unsupported_offpage_decal" );
                                              } );

                if( property == label.properties.end() )
                {
                    aStaged.result.diagnostics.push_back( MakePropertyDiagnostic(
                            RPT_SEVERITY_WARNING, label.source, wxS( "unsupported_offpage_decal" ),
                            PROPERTY_DISPOSITION::UNSUPPORTED,
                            wxS( "PADS unsupported label has no KiCad schematic representation" ) ) );
                }

                continue;
            }
            }

            if( auto* text = dynamic_cast<EDA_TEXT*>( item.get() ) )
            {
                text->SetTextAngle( EDA_ANGLE( label.textAngle, TENTHS_OF_A_DEGREE_T ) );
                applyTextPresentation( text, label.presentation, label.presentation.visible,
                                       aStaged.result.diagnostics );

                if( label.source.version == 0x0009 )
                {
                    if( auto* globalLabel =
                                dynamic_cast<SCH_GLOBALLABEL*>( item.get() ) )
                    {
                        globalLabel->SetVertJustify(
                                GR_TEXT_V_ALIGN_CENTER );
                    }
                }
            }

            // A PADS NETNAMES record can become a local KiCad
            // SCH_LABEL through more than one path:
            //
            //  - an explicitly resolved bus entry
            //  - a member net known to be local to a bus
            //
            // Do not key the presentation fix only on
            // netNameBusEntryRecordIndex.  The concrete KiCad type is the
            // authoritative distinction here: GLOBAL source semantics that
            // materialized as SCH_LABEL are local electrical NETNAMES.
            //
            // SetSpinStyle() must run after applyTextPresentation(), because
            // that function changes angle/justification.
            if( label.kind == MODEL_LABEL_KIND::GLOBAL )
            {
                if( auto* localLabel =
                            dynamic_cast<SCH_LABEL*>( item.get() ) )
                {
                    localLabel->SetSpinStyle(
                            padsBusEntryLabelSpinStyle(
                                    label.textOffset ) );
                }
            }

            if( label.kind == MODEL_LABEL_KIND::GLOBAL
                && label.definition.id.IsValid() )
            {
                auto* offpageLabel =
                        dynamic_cast<SCH_LABEL_BASE*>( item.get() );

                if( !offpageLabel )
                {
                    THROW_IO_ERROR(
                            FormatParserError(
                                    label.source,
                                    wxS( "off-page label materialized as an incompatible KiCad item" ) ) );
                }

                applyOffpageDirection(
                        offpageLabel,
                        label,
                        definitionById(
                                aIndex,
                                label.definition.id ) );


                fitOffpageBodyHeight( offpageLabel, label );

                // PADS Logic OFFPAGE CAEDECALs include a graphical terminal
                // 100 half-mil units long (50 mil).  Preserve the original
                // electrical point, extend the net by that amount, and move
                // only the KiCad global-label body by the same amount.
                if( label.source.version == 0x0006
                    || label.source.version == 0x0007
                    || label.source.version == 0x0009
                    || label.source.version == 0x000D )
                {
                    constexpr int64_t PADS_OFFPAGE_STUB_HALF_MILS = 100;
                    const int stub = toIU( PADS_OFFPAGE_STUB_HALF_MILS );

                    const VECTOR2I electricalPoint =
                            offpageLabel->GetPosition();

                    const BOX2I body =
                            offpageLabel->GetBodyBoundingBox( nullptr );

                    VECTOR2I delta;

                    const bool horizontal =
                            offpageLabel->GetSpinStyle() == SPIN_STYLE::LEFT
                            || offpageLabel->GetSpinStyle() == SPIN_STYLE::RIGHT;

                    if( horizontal )
                    {
                        delta = body.GetCenter().x < electricalPoint.x
                                ? VECTOR2I( -stub, 0 )
                                : VECTOR2I(  stub, 0 );
                    }
                    else
                    {
                        delta = body.GetCenter().y < electricalPoint.y
                                ? VECTOR2I( 0, -stub )
                                : VECTOR2I( 0,  stub );
                    }

                    offpageLabel->SetPosition(
                            electricalPoint + delta );

                    auto stubWire =
                            std::make_unique<SCH_LINE>(
                                    electricalPoint,
                                    LAYER_WIRE );

                    stubWire->SetEndPoint(
                            electricalPoint + delta );

                    stubWire->SetStroke(
                            STROKE_PARAMS(
                                    0,
                                    LINE_STYLE::SOLID ) );

                    aScreen->Append( stubWire.get() );
                    stubWire.release();

                    ++aStaged.result.counts.wires;
                }
            }

            if( label.globalNetRecordIndex
                && ( dynamic_cast<SCH_GLOBALLABEL*>( item.get() )
                     || label.kind == MODEL_LABEL_KIND::GROUND
                     || label.kind == MODEL_LABEL_KIND::POWER ) )
            {
                aStaged.signalGlobalAnchors.emplace( *label.globalNetRecordIndex,
                                                     label.text.text );
            }

            aScreen->Append( item.get() );
            item.release();
            ++aStaged.result.counts.labels;
        }

        for( const MODEL_TEXT* sourceTextPointer : MODEL_INDEX::ForSheet( aIndex.textsBySheet, aSourceSheet.id ) )
        {
            const MODEL_TEXT& sourceText = *sourceTextPointer;

            std::unique_ptr<SCH_TEXT> text =
                    makePageText( sourceText.text, sourceText.position, sourceText.angle, sourceText.presentation,
                                  pageHeight, aStaged.result.diagnostics );

            // Visual calibration against PADS Logic V9.  Apply this only to
            // free text that is actually rendered with the native PADS stroke
            // font.  Newstroke fallback and all other text classes retain
            // their existing dimensions.

            aScreen->Append( text.get() );
            text.release();
            ++aStaged.result.counts.texts;
        }

        for( const MODEL_PAGE_GRAPHIC* pageGraphicPointer :
             MODEL_INDEX::ForSheet( aIndex.graphicsBySheet, aSourceSheet.id ) )
        {
            const MODEL_PAGE_GRAPHIC& pageGraphic = *pageGraphicPointer;

            if( pageGraphic.graphic.kind == MODEL_GRAPHIC_KIND::TEXT )
            {
                appendPageGraphic( aScreen, pageGraphic.graphic, pageHeight, aStaged.result.diagnostics );
                ++aStaged.result.counts.texts;
            }
            else
            {
                aStaged.result.counts.graphics +=
                        appendPageGraphic( aScreen, pageGraphic.graphic, pageHeight, aStaged.result.diagnostics );
            }
        }

        for( const MODEL_EMBEDDED_IMAGE* sourceImage : MODEL_INDEX::ForSheet( aIndex.imagesBySheet, aSourceSheet.id ) )
        {
            std::unique_ptr<SCH_BITMAP> bitmap =
                    makeEmbeddedImage( *sourceImage, pageHeight, aStaged.result.diagnostics );

            if( !bitmap )
                continue;

            aScreen->Append( bitmap.get() );
            bitmap.release();
            ++aStaged.result.counts.images;
        }
    }


    std::unique_ptr<SCH_SYMBOL> makeHierarchicalGeometrySymbol(
            STAGED_SCHEMATIC& aStaged,
            const MODEL_INDEX& aIndex,
            const MODEL_SHEET& aParentSheet,
            const MODEL_PLACEMENT& aPlacement,
            const SCH_SHEET_PATH& aParentPath )
    {
        const PAGE_INFO page = pageInfo( aParentSheet );
        const int pageHeight =
                page.GetHeightIU( schIUScale.IU_PER_MILS );

        /*
         * Reuse the historical pseudo-symbol only as a geometry transform.
         *
         * Its pins already contain the complete KiCad transform:
         *
         *   PADS local coordinates
         *   + placement rotation
         *   + placement mirrors
         *   + resolved pin length
         *
         * The symbol is never appended to the screen.
         */
        return makeSymbol(
                aStaged.librarySymbolVariants,
                aIndex,
                aPlacement,
                aParentPath,
                pageHeight,
                aStaged.result.diagnostics );
    }


    void appendHierarchicalSheetInterface(
            STAGED_SCHEMATIC& aStaged,
            const MODEL_INDEX& aIndex,
            const MODEL_PLACEMENT& aPlacement,
            const SCH_SHEET_PATH& aParentPath,
            SCH_SYMBOL& aGeometrySymbol,
            SCH_SHEET* aChildSheet,
            SCH_SCREEN* aParentScreen )
    {
        if( !aChildSheet || !aParentScreen )
            THROW_IO_ERROR( wxS( "cannot build hierarchy interface without sheet/screen" ) );

        const MODEL_SYMBOL_DEFINITION& definition =
                definitionById( aIndex, aPlacement.definition.id );

        const std::vector<SCH_PIN*> geometryPins =
                aGeometrySymbol.GetPins( &aParentPath );

        std::vector<bool> usedGeometryPins(
                geometryPins.size(), false );

        size_t createdPins = 0;

        for( const PLACED_PIN_REFERENCE& placedPin : aPlacement.pins )
        {
            const MODEL_PIN_DEFINITION& sourcePin =
                    pinById(
                            aIndex,
                            definition,
                            placedPin.id );

            /*
             * Match by the authored local terminal point.
             *
             * Do not use the displayed pin number: hierarchical PADS pins may
             * contain "#E", whose semantics are unresolved and which is NOT a
             * KiCad hierarchy pin number.
             *
             * Consume matches one-by-one so coincident physical terminals are
             * not silently deduplicated.
             */
            const VECTOR2I sourceLocal =
                    localPoint( sourcePin.position );

            SCH_PIN* geometryPin = nullptr;

            for( size_t i = 0; i < geometryPins.size(); ++i )
            {
                if( usedGeometryPins[i] )
                    continue;

                SCH_PIN* candidate = geometryPins[i];

                if( !candidate
                    || candidate->GetLocalPosition() != sourceLocal )
                {
                    continue;
                }

                geometryPin = candidate;
                usedGeometryPins[i] = true;
                break;
            }

            if( !geometryPin )
            {
                THROW_IO_ERROR(
                        FormatParserError(
                                placedPin.source,
                                wxS( "hierarchical terminal geometry does not match temporary symbol" ) ) );
            }

            auto netIt =
                    aIndex.netsByPlacementPin.find(
                            { aPlacement.id, placedPin.id } );

            if( netIt == aIndex.netsByPlacementPin.end()
                || !netIt->second )
            {
                /*
                 * No electrical identity has been proven for this physical
                 * terminal.  Keep the hierarchy conversion conservative:
                 * neither invent a port name nor reuse "#E".
                 */
                aStaged.result.diagnostics.push_back(
                        { RPT_SEVERITY_WARNING,
                          placedPin.source,
                          wxS( "hierarchical terminal has no resolved parent net; "
                               "sheet pin was not created" ) } );
                continue;
            }

            const MODEL_NET& net = *netIt->second;

            if( net.name.text.IsEmpty() )
            {
                aStaged.result.diagnostics.push_back(
                        { RPT_SEVERITY_WARNING,
                          net.source,
                          wxS( "hierarchical terminal parent net has no name; "
                               "sheet pin was not created" ) } );
                continue;
            }

            /*
             * SCH_PIN::GetPosition() is the authored PADS wire endpoint after
             * the complete placement transform.
             *
             * SCH_PIN::GetPinRoot() is the body attachment point after the
             * same transform and the parser-resolved pin length.
             */
            const VECTOR2I terminalEndpoint =
                    geometryPin->GetPosition();

            const VECTOR2I bodyRoot =
                    geometryPin->GetPinRoot();

            auto sheetPin =
                    std::make_unique<SCH_SHEET_PIN>(
                            aChildSheet,
                            bodyRoot,
                            net.name.text );

            /*
             * PADS hierarchy electrical direction is not yet independently
             * decoded.  Preserve connectivity without inventing direction.
             */
            sheetPin->SetShape(
                    LABEL_FLAG_SHAPE::L_UNSPECIFIED );

            /*
             * KiCad requires a sheet pin on the sheet perimeter.  GetPinRoot()
             * should normally already be there; ConstrainOnEdge() also handles
             * small source/body discrepancies without touching the old wire
             * endpoint.
             */
            sheetPin->ConstrainOnEdge(
                    bodyRoot,
                    true );

            const VECTOR2I sheetPinPosition =
                    sheetPin->GetPosition();

            SCH_SHEET_PIN* sheetPinPtr =
                    sheetPin.release();

            aChildSheet->AddPin( sheetPinPtr );
            ++createdPins;

            /*
             * Preserve the original PADS connection endpoint exactly.
             *
             * The new KiCad sheet pin belongs on the body edge, so bridge the
             * difference with a short wire instead of moving source geometry.
             */
            if( sheetPinPosition != terminalEndpoint )
            {
                auto stub =
                        std::make_unique<SCH_LINE>(
                                sheetPinPosition,
                                LAYER_WIRE );

                stub->SetEndPoint( terminalEndpoint );
                stub->SetStroke(
                        STROKE_PARAMS(
                                0,
                                LINE_STYLE::SOLID ) );

                aParentScreen->Append( stub.get() );
                stub.release();

                ++aStaged.result.counts.wires;
            }
        }

        if( createdPins != aPlacement.pins.size() )
        {
            aStaged.result.diagnostics.push_back(
                    { RPT_SEVERITY_WARNING,
                      aPlacement.source,
                      wxString::Format(
                              wxS( "hierarchical placement created %zu of %zu "
                                   "source sheet pins" ),
                              createdPins,
                              aPlacement.pins.size() ) } );
        }
    }


    // Stage a real extra top-level sheet, using the same forest ownership
    // and commit path as native PADS sheets.  Never edit live schematic data.
    void stageSignalPinsSheet( STAGED_SCHEMATIC& aStaged, const PADS_SCH_MODEL& aModel,
                               const MODEL_INDEX& aIndex, SCHEMATIC* aSchematic,
                               std::set<wxString>& aUsedFilenames )
    {
        if( aStaged.signalUnitSources.empty() )
            return;

        using ASSIGNMENTS = std::vector<const MODEL_SIGNAL_ASSIGNMENT*>;
        std::map<uint32_t, ASSIGNMENTS> groups;
        std::map<wxString, std::set<uint32_t>> recordsByName;

        for( const MODEL_NET& net : aModel.nets )
        {
            if( net.globalNetRecordIndex )
                recordsByName[net.name.text].insert( *net.globalNetRecordIndex );
        }

        for( const MODEL_SIGNAL_ASSIGNMENT& assignment : aModel.signalAssignments )
            groups[assignment.globalPart].push_back( &assignment );

        // Classify ground from native POWER/GROUND objects with the same
        // electrical identity, never from spelling such as GND or VSS.
        // Other resolved SIGPIN nets use a generic power arrow; the VALUE
        // carries the actual net name, including negative rails and overrides.
        using NET_KEY = std::pair<uint32_t, wxString>;
        std::map<NET_KEY, std::set<std::string>> groundStyles;
        std::set<NET_KEY> nativePowerNets;

        for( const MODEL_LABEL& label : aModel.labels )
        {
            if( !label.globalNetRecordIndex )
                continue;

            const NET_KEY key{ *label.globalNetRecordIndex, label.text.text };

            if( label.kind == MODEL_LABEL_KIND::GROUND )
                groundStyles[key].insert( padsPowerStyle( label ) );
            else if( label.kind == MODEL_LABEL_KIND::POWER )
                nativePowerNets.insert( key );
        }

        struct JOB
        {
            const STAGED_SCHEMATIC::SIGNAL_UNIT_SOURCE* source;
            const MODEL_PART_TYPE* part;
            std::map<wxString, const MODEL_SIGNAL_ASSIGNMENT*> assignments;
        };

        std::vector<JOB> jobs;
        std::set<PLACEMENT_ID> represented;
        int bodyWidth = 600;
        int halfHeight = 350;
        size_t maxText = 8;

        for( const auto& [globalPart, assignments] : groups )
        {
            std::set<PLACEMENT_ID> owners;
            for( const MODEL_SIGNAL_ASSIGNMENT* assignment : assignments )
                owners.insert( assignment->placements.begin(), assignment->placements.end() );

            const STAGED_SCHEMATIC::SIGNAL_UNIT_SOURCE* source = nullptr;
            bool compatible = true;

            for( PLACEMENT_ID owner : owners )
            {
                auto it = aStaged.signalUnitSources.find( owner );
                if( it == aStaged.signalUnitSources.end() )
                {
                    compatible = false;
                    continue;
                }

                if( !source )
                    source = &it->second;
                else if( source->reference != it->second.reference
                         || source->symbol->GetLibId() != it->second.symbol->GetLibId() )
                    compatible = false;
            }

            if( !source )
                continue;

            // No other physical group may reuse this reference, even if it
            // happens to use an identical library symbol.
            if( source->reference.IsEmpty()
                || aStaged.physicalReferences.at( source->reference ) != owners )
                compatible = false;

            if( !compatible )
            {
                aStaged.result.diagnostics.push_back( MakePropertyDiagnostic(
                        RPT_SEVERITY_WARNING, assignments.front()->source, wxS( "signal_pin_unit" ),
                        PROPERTY_DISPOSITION::UNSUPPORTED,
                        wxS( "PADS SIGPIN unit has incompatible physical component placements" ) ) );
                continue;
            }

            const MODEL_PART_TYPE& part = partById( aIndex, source->placement->partType.id );
            JOB job{ source, &part, {} };

            for( const MODEL_SIGNAL_ASSIGNMENT* assignment : assignments )
            {
                if( !job.assignments.emplace( assignment->number, assignment ).second )
                    compatible = false;
            }

            if( !compatible )
            {
                aStaged.result.diagnostics.push_back( MakePropertyDiagnostic(
                        RPT_SEVERITY_WARNING, assignments.front()->source, wxS( "signal_pin_unit" ),
                        PROPERTY_DISPOSITION::UNSUPPORTED,
                        wxS( "PADS SIGPIN unit has duplicate assignments" ) ) );
                continue;
            }

            for( const MODEL_SIGNAL_PIN& pin : part.signalPins )
                maxText = std::max( maxText, pin.name.text.length() );

            for( const MODEL_SIGNAL_ASSIGNMENT* assignment : assignments )
                maxText = std::max( maxText, assignment->candidateNet.length() );

            maxText = std::max( maxText, part.name.text.length() );
            maxText = std::max( maxText, source->reference.length() );
            const SIGNAL_PIN_LAYOUT layout = signalPinLayout( part );
            bodyWidth = std::max( bodyWidth, layout.width );
            halfHeight = std::max( halfHeight, layout.halfHeight );
            represented.insert( owners.begin(), owners.end() );
            jobs.push_back( std::move( job ) );
            wxLogMessage( wxS( "PADS SIGPIN SHEET GlobalPART=%u ref=%s" ),
                          unsigned( globalPart ), source->reference.c_str() );
        }

        for( const auto& [id, source] : aStaged.signalUnitSources )
        {
            if( !represented.contains( id ) )
            {
                aStaged.result.diagnostics.push_back( MakePropertyDiagnostic(
                        RPT_SEVERITY_WARNING, source.placement->source, wxS( "signal_pin_unit" ),
                        PROPERTY_DISPOSITION::UNSUPPORTED,
                        wxS( "PADS SIGPIN library unit has no unambiguous physical owner" ) ) );
            }
        }

        if( jobs.empty() )
            return;

        std::ranges::sort( jobs, {}, []( const JOB& aJob ) { return aJob.source->reference; } );
        // Match the first native page (including orientation). Keep the existing
        // unit spacing and create additional pages instead of enlarging the paper.
        const MODEL_SHEET& nativePage = *std::min_element(
                aModel.sheets.begin(), aModel.sheets.end(),
                []( const MODEL_SHEET& a, const MODEL_SHEET& b ) { return a.index < b.index; } );
        const PAGE_INFO page = pageInfo( nativePage );
        const int pageWidth = static_cast<int>( nativePage.pageSize.x / 2 );
        const int pageHeight = static_cast<int>( nativePage.pageSize.y / 2 );
        const auto mil = []( int aValue ) { return schIUScale.MilsToIU( aValue ); };
        const int columnWidth = bodyWidth + 2500 + 150 * static_cast<int>( maxText );
        const int rowHeight = 2 * halfHeight + 2000;
        // The imported worksheet is shared by all screens. Use the same
        // selection as the embedded worksheet staging below. Its coordinates
        // are anchored to the bottom right, with zero worksheet margins.
        int frameLeft = 500;
        int frameTop = 500;
        int frameRight = 500;
        int frameBottom = 500;

        if( !aModel.worksheets.empty() )
        {
            auto worksheet = std::ranges::find_if( aModel.worksheets,
                    []( const MODEL_WORKSHEET& aWorksheet )
                    {
                        return aWorksheet.name.text == wxS( "DRW5982" );
                    } );

            if( worksheet == aModel.worksheets.end() )
                worksheet = aModel.worksheets.begin();

            auto sourceSheet = std::ranges::find( aModel.sheets, worksheet->sheet.id,
                                                 &MODEL_SHEET::id );

            if( sourceSheet != aModel.sheets.end() )
            {
                const auto inspectEdge = [&]( const SOURCE_POINT& a, const SOURCE_POINT& b )
                {
                    const int x1 = pageWidth - static_cast<int>( ( sourceSheet->pageSize.x - a.x ) / 2 );
                    const int x2 = pageWidth - static_cast<int>( ( sourceSheet->pageSize.x - b.x ) / 2 );
                    const int y1 = pageHeight - static_cast<int>( a.y / 2 );
                    const int y2 = pageHeight - static_cast<int>( b.y / 2 );

                    // Long orthogonal edges near the page perimeter are
                    // frame candidates; short grid ticks are not.
                    if( y1 == y2 && std::abs( x2 - x1 ) >= pageWidth / 2 )
                    {
                        if( y1 >= 0 && y1 <= pageHeight / 4 )
                            frameTop = std::max( frameTop, y1 );

                        if( y1 <= pageHeight && y1 >= 3 * pageHeight / 4 )
                            frameBottom = std::max( frameBottom, pageHeight - y1 );
                    }

                    if( x1 == x2 && std::abs( y2 - y1 ) >= pageHeight / 2 )
                    {
                        if( x1 >= 0 && x1 <= pageWidth / 4 )
                            frameLeft = std::max( frameLeft, x1 );

                        if( x1 <= pageWidth && x1 >= 3 * pageWidth / 4 )
                            frameRight = std::max( frameRight, pageWidth - x1 );
                    }
                };

                for( const MODEL_GRAPHIC& graphic : worksheet->graphics )
                {
                    if( graphic.kind == MODEL_GRAPHIC_KIND::RECTANGLE && graphic.points.size() >= 2 )
                    {
                        const auto& a = graphic.points[0];
                        const auto& b = graphic.points[1];
                        const SOURCE_POINT c{ a.x, b.y, graphic.source };
                        const SOURCE_POINT d{ b.x, a.y, graphic.source };
                        inspectEdge( a, c );
                        inspectEdge( c, b );
                        inspectEdge( b, d );
                        inspectEdge( d, a );
                    }
                    else if( graphic.kind == MODEL_GRAPHIC_KIND::LINE
                             || graphic.kind == MODEL_GRAPHIC_KIND::POLYLINE )
                    {
                        for( size_t i = 1; i < graphic.points.size(); ++i )
                            inspectEdge( graphic.points[i - 1], graphic.points[i] );
                    }
                }
            }
        }

        // Leave room inside the frame for the outward pin, wire, power
        // graphic and its text. Reserve a bottom band for title fields.
        const auto roundUp = []( int aValue ) { return 100 * ( ( aValue + 99 ) / 100 ); };
        const int leftMargin = roundUp( frameLeft + 650 + 60 * static_cast<int>( maxText ) );
        const int topMargin = roundUp( frameTop + 1000 );
        const int rightMargin = roundUp( frameRight + 500 );
        const int bottomMargin = roundUp( frameBottom + 2000 );
        const int fitColumns = ( pageWidth - leftMargin - rightMargin ) / columnWidth;
        const int fitRows = ( pageHeight - topMargin - bottomMargin + 1000 ) / rowHeight;
        const size_t columns = std::min<size_t>( 4, std::max( 1, fitColumns ) );
        const size_t rows = std::max( 1, fitRows );
        const size_t capacity = columns * rows;
        const size_t pageCount = ( jobs.size() + capacity - 1 ) / capacity;

        if( fitColumns < 1 || fitRows < 1 )
        {
            aStaged.result.diagnostics.push_back( MakePropertyDiagnostic(
                    RPT_SEVERITY_WARNING, nativePage.source, wxS( "signal_pin_layout" ),
                    PROPERTY_DISPOSITION::UNSUPPORTED,
                    wxS( "PADS SIGPIN layout may exceed native page dimensions; connections preserved" ) ) );
        }

        size_t pageOrdinal = 1;
        for( const MODEL_SHEET& nativeSheet : aModel.sheets )
            pageOrdinal = std::max( pageOrdinal, nativeSheet.index + 2 );

        // Capture the import date once, not a dynamic worksheet variable.
        const wxString importDate = wxDateTime::Now().FormatISODate();

        for( size_t pageIndex = 0; pageIndex < pageCount; ++pageIndex )
        {
            const size_t firstJob = pageIndex * capacity;
            const size_t endJob = std::min( jobs.size(), firstJob + capacity );
            const wxString sheetName = pageIndex == 0 ? wxS( "Signal Pins" )
                    : wxString::Format( wxS( "Signal Pins %zu" ), pageIndex + 1 );
            auto sheet = std::make_unique<SCH_SHEET>( aSchematic );
            auto* screen = new SCH_SCREEN( aSchematic );
            sheet->SetScreen( screen );
            sheet->SyncUuidToScreen();
            sheet->SetParent( &aSchematic->Root() );
            sheet->GetField( FIELD_T::SHEET_NAME )->SetText( sheetName );
            const wxString filename = sanitizedFilename( sheetName, aModel.sheets.size() + pageIndex,
                                                          aUsedFilenames );
            sheet->GetField( FIELD_T::SHEET_FILENAME )->SetText( filename );
            screen->SetFileName( filename );
            const wxString pageNumber = wxString::Format( wxS( "%zu" ), pageOrdinal + pageIndex );
            screen->SetPageNumber( pageNumber );
            SCH_SHEET_PATH path;
            path.push_back( sheet.get() );
            path.SetPageNumber( pageNumber );
            screen->SetPageSettings( page );
            // Inherit the same native title block as the page format, including
            // mapped comments and importer provenance. Override only the local
            // title, issue date and revision; never change the source screen or worksheet.
            applyTitleBlock( screen, nativePage, aModel.version, aModel.subversion,
                             aStaged.sourcePath );
            TITLE_BLOCK title = screen->GetTitleBlock();
            title.SetTitle( wxS( "PADS Signal Pins - generated connections" ) );
            title.SetDate( importDate );
            title.SetRevision( wxS( "1.0" ) );
            screen->SetTitleBlock( title );

            std::vector<SCH_SYMBOL*> generatedUnits;
            generatedUnits.reserve( endJob - firstJob );

            for( size_t i = firstJob; i < endJob; ++i )
            {
                const JOB& job = jobs[i];
                const auto& source = *job.source;
                const int unit = std::max( 1, static_cast<int>( job.part->gates.size() ) ) + 1;
                const VECTOR2I position( mil( leftMargin + columnWidth * static_cast<int>( ( i - firstJob ) % columns ) ),
                                         mil( topMargin + halfHeight
                                              + rowHeight * static_cast<int>( ( i - firstJob ) / columns ) ) );
                auto symbol = std::make_unique<SCH_SYMBOL>();
                symbol->SetLibId( source.symbol->GetLibId() );
                symbol->SetLibSymbol( new LIB_SYMBOL( *source.symbol->GetLibSymbolRef() ) );
                symbol->SetPosition( position );
                symbol->SetOrientation( SYM_ORIENT_0 );
                symbol->SetUnit( unit );
                // Copy native attributes, including SIGPIN properties, without
                // reproducing their original decal-local graphical presentation.
                for( const MODEL_FIELD& field : source.placement->fields )
                {
                    if( field.name.text != wxS( "*" ) )
                        applyField( symbol.get(), field, aStaged.result.diagnostics, true );
                }

                symbol->SetRef( &path, source.reference );
                symbol->AddHierarchicalReference( path.Path(), source.reference, unit );
                symbol->SetValueFieldText( source.symbol->GetField( FIELD_T::VALUE )->GetText(), &path );
                symbol->SetFootprintFieldText( source.symbol->GetField( FIELD_T::FOOTPRINT )->GetText() );

                // Keep the generated unit readable independently of the native
                // decal's field positions, angles and visibility.
                for( FIELD_T fieldId : { FIELD_T::REFERENCE, FIELD_T::VALUE } )
                {
                    SCH_FIELD* field = symbol->GetField( fieldId );
                    field->SetTextSize( VECTOR2I( mil( 50 ), mil( 50 ) ) );
                    field->SetTextAngle( EDA_ANGLE( 0, DEGREES_T ) );
                    field->SetVisible( true );
                    field->SetPosition( position + VECTOR2I( mil( signalPinLayout( *job.part ).width + 300 + 50 * static_cast<int>( maxText ) ),
                                          mil( fieldId == FIELD_T::REFERENCE ? -50 : 50 ) ) );
                }

                std::set<wxString> emittedPins;
                for( const SCH_PIN* pin : symbol->GetPins( &path ) )
                {
                    const wxString number = pin->GetNumber();
                    auto found = job.assignments.find( number );
                    const MODEL_SIGNAL_ASSIGNMENT* assignment = found == job.assignments.end()
                                                                ? nullptr : found->second;
                    bool resolved = false;

                    if( assignment && assignment->unresolvedReason.IsEmpty()
                        && assignment->candidateGlobalNet && !assignment->candidateNet.IsEmpty() )
                    {
                        const uint32_t record = *assignment->candidateGlobalNet;
                        auto name = recordsByName.find( assignment->candidateNet );
                        resolved = name != recordsByName.end() && name->second.size() == 1
                                   && name->second.contains( record )
                                   && aStaged.signalGlobalAnchors.contains( { record, assignment->candidateNet } );
                    }

                    emittedPins.insert( number );

                    if( !resolved )
                    {
                        aStaged.result.diagnostics.push_back( MakePropertyDiagnostic(
                                RPT_SEVERITY_WARNING, assignment ? assignment->source : source.placement->source,
                                wxS( "signal_pin_net" ), PROPERTY_DISPOSITION::UNSUPPORTED,
                                wxString::Format( wxS( "PADS SIGPIN %s pin %s has no proven global connection; left unwired" ),
                                                  source.reference.c_str(), number.c_str() ) ) );
                        continue;
                    }

                    // Use the actual transformed KiCad pin anchor, not the
                    // synthetic library coordinates or a guessed unit transform.
                    const VECTOR2I anchor = pin->GetPosition();
                    // The actual anchor is in sheet coordinates. The generated
                    // unit has orientation zero; vertical pins extend outward.
                    const bool lateral = anchor.x < position.x;
                    const bool lower = !lateral && anchor.y > position.y;
                    const VECTOR2I end = anchor + ( lateral ? VECTOR2I( mil( -200 ), 0 )
                                                          : VECTOR2I( 0, mil( lower ? 200 : -200 ) ) );
                    auto wire = std::make_unique<SCH_LINE>( anchor, LAYER_WIRE );
                    wire->SetEndPoint( end );
                    wire->SetStroke( STROKE_PARAMS( 0, LINE_STYLE::SOLID ) );
                    MODEL_LABEL power;
                    power.source = assignment->source;
                    power.text.text = assignment->candidateNet;
                    power.globalNetRecordIndex = assignment->candidateGlobalNet;
                    power.kind = MODEL_LABEL_KIND::POWER;
                    // Canonical synthetic arrow. The decal selector is not the
                    // electrical name: makePowerSymbol sets VALUE from text.
                    power.decalName.text = wxS( "+" );

                    const NET_KEY key{ *assignment->candidateGlobalNet, assignment->candidateNet };
                    auto ground = groundStyles.find( key );

                    if( ground != groundStyles.end() && !nativePowerNets.contains( key ) )
                    {
                        power.kind = MODEL_LABEL_KIND::GROUND;
                        power.decalName.text = wxS( "GND" );

                        if( ground->second.size() == 1 )
                        {
                            const std::string& style = *ground->second.begin();
                            if( style == "GNDA" )
                                power.decalName.text = wxS( "AGND" );
                            else if( style == "Chassis" )
                                power.decalName.text = wxS( "CHGND" );
                        }
                    }

                    // Point the graphic away from the library body. An override
                    // that changes polarity cannot change the shared pin side.
                    const bool downward = lateral
                            ? ( power.kind == MODEL_LABEL_KIND::GROUND
                                || signalPinSide( assignment->candidateNet ) == SIGNAL_PIN_SIDE::BOTTOM )
                            : lower;
                    const bool nativeDown = power.kind == MODEL_LABEL_KIND::GROUND;
                    power.symbolAngle = downward != nativeDown ? 1800 : 0;

                    const SIGNAL_PIN_SIDE effectiveSide = nativeDown ? SIGNAL_PIN_SIDE::BOTTOM
                            : signalPinSide( assignment->candidateNet );
                    if( !lateral && effectiveSide != SIGNAL_PIN_SIDE::LEFT
                        && ( effectiveSide == SIGNAL_PIN_SIDE::BOTTOM ) != lower )
                    {
                        wxLogMessage( wxS( "PADS SIGPIN polarity override ref=%s pin=%s NET=%s: "
                                           "retaining default library side" ),
                                      source.reference.c_str(), number.c_str(), assignment->candidateNet.c_str() );
                    }

                    // Reuse the native importer's global-power constructor and
                    // project-wide ordinal. The endpoint is already in KiCad IU.
                    const int powerOrdinal = aStaged.nextPowerOrdinal++;
                    auto powerSymbol = makePowerSymbol( power, nullptr, path, 0, powerOrdinal,
                                                         aStaged.result.diagnostics, end );
                    screen->Append( wire.release() );
                    screen->Append( powerSymbol.release() );
                    ++aStaged.result.counts.wires;
                    ++aStaged.result.counts.symbols;
                    ++aStaged.result.counts.labels;
                    wxLogMessage( wxS( "PADS SIGPIN WIRE ref=%s unit=%d pin=%s NET=%s #PWR%04d kind=%s" ),
                                  source.reference.c_str(), unit, number.c_str(),
                                  assignment->candidateNet.c_str(), powerOrdinal,
                                  power.kind == MODEL_LABEL_KIND::GROUND ? wxS( "GROUND" ) : wxS( "POWER" ) );
                }

                for( const auto& [number, assignment] : job.assignments )
                {
                    if( !emittedPins.contains( number ) )
                    {
                        aStaged.result.diagnostics.push_back( MakePropertyDiagnostic(
                                RPT_SEVERITY_WARNING, assignment->source, wxS( "signal_pin_number" ),
                                PROPERTY_DISPOSITION::UNSUPPORTED,
                                wxString::Format( wxS( "PADS SIGPIN %s pin %s has no library pin" ),
                                                  source.reference.c_str(), number.c_str() ) ) );
                    }
                }

                generatedUnits.push_back( symbol.get() );
                screen->Append( symbol.release() );
                ++aStaged.result.counts.symbols;
            }

            // Equivalent to the native Autoplace Fields (O) command. Wait
            // until the entire page is populated so wires, power symbols
            // and neighboring units participate in collision detection.
            for( SCH_SYMBOL* symbol : generatedUnits )
            {
                symbol->AutoplaceFields( screen, AUTOPLACE_MANUAL );
                screen->Update( symbol, false );
            }

            // Center the actual generated group after field autoplace. The
            // worksheet is not a screen item and must not be moved. Collect
            // pointers before updating the spatial index (which mutates it).
            std::vector<SCH_ITEM*> generatedItems;
            BOX2I bounds;
            bool haveBounds = false;
            const auto includeBox = [&]( const BOX2I& aBox )
            {
                if( haveBounds )
                    bounds.Merge( aBox );
                else
                {
                    bounds = aBox;
                    haveBounds = true;
                }
            };

            for( SCH_ITEM* item : screen->Items() )
            {
                generatedItems.push_back( item );

                if( item->Type() == SCH_SYMBOL_T )
                {
                    auto* symbol = static_cast<SCH_SYMBOL*>( item );
                    includeBox( symbol->GetBodyAndPinsBoundingBox() );
                    std::vector<SCH_FIELD*> fields;
                    symbol->GetFields( fields, true );

                    for( const SCH_FIELD* field : fields )
                        includeBox( field->GetBoundingBox() );
                }
                else
                {
                    includeBox( item->GetBoundingBox() );
                }
            }

            if( haveBounds )
            {
                // Keep a small clearance inside the frame and reserve the
                // bottom band for title cells, as in the capacity estimate.
                const VECTOR2I usableMin( mil( frameLeft + 200 ), mil( frameTop + 200 ) );
                const VECTOR2I usableMax( mil( pageWidth - frameRight - 200 ),
                                          mil( pageHeight - bottomMargin ) );
                const int grid = mil( 50 );
                const VECTOR2I lo = bounds.GetOrigin();
                const VECTOR2I hi = bounds.GetEnd();
                bool fits = true;
                const auto centeredShift = [&]( int aMin, int aMax, int aLo, int aHi )
                {
                    const int desired = KiROUND( ( double( aMin ) + aMax - aLo - aHi )
                                                 / ( 2.0 * grid ) );
                    const int first = static_cast<int>( std::ceil( ( double( aMin ) - aLo ) / grid ) );
                    const int last = static_cast<int>( std::floor( ( double( aMax ) - aHi ) / grid ) );

                    if( first > last )
                    {
                        fits = false;
                        return desired * grid;
                    }

                    return std::clamp( desired, first, last ) * grid;
                };
                const VECTOR2I delta( centeredShift( usableMin.x, usableMax.x, lo.x, hi.x ),
                                      centeredShift( usableMin.y, usableMax.y, lo.y, hi.y ) );

                if( !fits )
                {
                    aStaged.result.diagnostics.push_back( MakePropertyDiagnostic(
                            RPT_SEVERITY_WARNING, nativePage.source, wxS( "signal_pin_layout" ),
                            PROPERTY_DISPOSITION::UNSUPPORTED,
                            wxS( "PADS SIGPIN centered group exceeds usable worksheet area; connections preserved" ) ) );
                }

                for( SCH_ITEM* item : generatedItems )
                {
                    item->Move( delta );
                    screen->Update( item, false );
                }
            }

            aStaged.hierarchy.push_back( path );
            aStaged.topLevelIndex.insert( sheet.get() );
            aStaged.topLevelSheets.push_back( sheet.get() );
            aStaged.topLevelOwners.push_back( std::move( sheet ) );
            ++aStaged.result.counts.sheets;
            wxLogMessage( wxS( "PADS SIGPIN SHEET units=%zu file=%s" ), endJob - firstJob, filename.c_str() );
        }
    }


    void stageSheetTree(
            STAGED_SCHEMATIC& aStaged,
            const MODEL_INDEX& aIndex,
            const MODEL_SHEET& aSourceSheet,
            SCH_SHEET* aSheet,
            const SCH_SHEET_PATH& aPath,
            SCHEMATIC* aSchematic,
            std::set<wxString>& aUsedFilenames,
            const std::set<PLACEMENT_ID>& aMaterializedHierarchyPlacements,
            const std::set<const MODEL_LABEL*>& aHierarchicalOffpageLabels,
            std::set<SHEET_ID>& aRepresentedSourceSheets,
            uint16_t aVersion,
            uint16_t aSubversion )
    {
        if( !aSheet || !aSheet->GetScreen() )
            THROW_IO_ERROR( wxS( "cannot stage PADS sheet tree without a screen" ) );

        if( !aRepresentedSourceSheets.insert( aSourceSheet.id ).second )
        {
            THROW_IO_ERROR(
                    FormatParserError(
                            aSourceSheet.source,
                            wxS( "source sheet was instantiated more than once in staged hierarchy" ) ) );
        }

        stageSheetContent(
                aStaged,
                aIndex,
                aSourceSheet,
                aSheet->GetScreen(),
                aPath,
                aVersion,
                aSubversion,
                &aMaterializedHierarchyPlacements,
                &aHierarchicalOffpageLabels );

        for( const MODEL_PLACEMENT* placement :
             MODEL_INDEX::ForSheet(
                     aIndex.placementsBySheet,
                     aSourceSheet.id ) )
        {
            if( !aMaterializedHierarchyPlacements.contains( placement->id ) )
                continue;

            if( !placement->childSheet )
            {
                THROW_IO_ERROR(
                        FormatParserError(
                                placement->source,
                                wxS( "materialized hierarchical placement has no child sheet" ) ) );
            }

            const MODEL_SHEET& childSource =
                    sheetById( aIndex, placement->childSheet->id );

            if( aRepresentedSourceSheets.contains( childSource.id ) )
            {
                THROW_IO_ERROR(
                        FormatParserError(
                                placement->source,
                                wxS( "hierarchical child sheet would be instantiated more than once" ) ) );
            }

            std::unique_ptr<SCH_SYMBOL> geometrySymbol =
                    makeHierarchicalGeometrySymbol(
                            aStaged,
                            aIndex,
                            aSourceSheet,
                            *placement,
                            aPath );

            BOX2I body =
                    geometrySymbol->GetBodyBoundingBox();

            body.Normalize();

            if( body.GetWidth() <= 0
                || body.GetHeight() <= 0 )
            {
                THROW_IO_ERROR(
                        FormatParserError(
                                placement->source,
                                wxS( "hierarchical placement has an empty body bounding box" ) ) );
            }

            auto child =
                    std::make_unique<SCH_SHEET>(
                            aSheet,
                            body.GetOrigin(),
                            body.GetSize() );

            auto* childScreen = new SCH_SCREEN( aSchematic );
            child->SetScreen( childScreen );

            child->GetField( FIELD_T::SHEET_NAME )
                    ->SetText( childSource.name.text );

            const wxString filename =
                    sanitizedFilename(
                            childSource.name.text,
                            childSource.index,
                            aUsedFilenames );

            child->GetField( FIELD_T::SHEET_FILENAME )
                    ->SetText( filename );

            child->GetField( FIELD_T::SHEET_FILENAME )
                    ->SetVisible( false );

            childScreen->SetFileName( filename );

            const wxString pageNumber =
                    wxString::Format(
                            wxS( "%zu" ),
                            childSource.index + 1 );

            childScreen->SetPageNumber( pageNumber );

            child->AutoplaceFields( nullptr, AUTOPLACE_AUTO );

            /*
             * Build the parent-side hierarchy interface before inserting the
             * sheet into the R-tree so its final sheet-pin geometry already
             * belongs to the object when it is indexed.
             */
            appendHierarchicalSheetInterface(
                    aStaged,
                    aIndex,
                    *placement,
                    aPath,
                    *geometrySymbol,
                    child.get(),
                    aSheet->GetScreen() );

            SCH_SHEET* childPtr = child.get();

            /*
             * SCH_SCREEN::Append() transfers normal item ownership to the
             * screen R-tree and installs the correct parent relationship.
             */
            aSheet->GetScreen()->Append( child.release() );

            SCH_SHEET_PATH childPath( aPath );
            childPath.push_back( childPtr );
            childPath.SetPageNumber( pageNumber );

            aStaged.hierarchy.push_back( childPath );

            stageSheetTree(
                    aStaged,
                    aIndex,
                    childSource,
                    childPtr,
                    childPath,
                    aSchematic,
                    aUsedFilenames,
                    aMaterializedHierarchyPlacements,
                    aHierarchicalOffpageLabels,
                    aRepresentedSourceSheets,
                    aVersion,
                    aSubversion );
        }
    }


} // namespace


BUILD_RESULT PADS_SCH_BINARY_BUILDER::Build( const PADS_SCH_MODEL& aModel, SCHEMATIC* aSchematic,
                                             SCH_SHEET* aAppendToMe, const wxString& aSourcePath )
{
    if( !aSchematic )
        THROW_IO_ERROR( wxS( "cannot build a PADS schematic without a destination" ) );

    if( aSourcePath.IsEmpty() )
        THROW_IO_ERROR( wxS( "cannot build a PADS schematic without a source filename" ) );

    if( aModel.sheets.empty() )
        THROW_IO_ERROR( FormatParserError( aModel.source, wxS( "schematic model has no sheets" ) ) );

    if( aAppendToMe && !aAppendToMe->GetScreen() )
        THROW_IO_ERROR( wxS( "cannot append a PADS schematic to a sheet without a screen" ) );

    aModel.ValidateOrThrow();
    std::vector<const MODEL_SHEET*> sourceSheets;
    sourceSheets.reserve( aModel.sheets.size() );

    for( const MODEL_SHEET& sheet : aModel.sheets )
        sourceSheets.push_back( &sheet );

    std::ranges::sort( sourceSheets, {}, &MODEL_SHEET::index );

    MODEL_INDEX      modelIndex( aModel );
    STAGED_SCHEMATIC staged;
    staged.sourcePath = wxFileName( aSourcePath ).GetAbsolutePath();

    // Load the PADS reference font for V6 baseline measurements independently
    // of the size policy.  The global fit gate also covers worksheet text.
    KIFONT::FONT* padsStrokeFont =
            ( ENABLE_LOCAL_STROKE_AUTOFIT || aModel.version == 0x0006 )
                    ? preparePadsStrokeFont( aModel, staged.result.diagnostics )
                    : nullptr;

    PADS_STROKE_FONT_SCOPE padsStrokeFontScope(
            padsStrokeFont );

    staged.result.counts.sheets = aModel.sheets.size();
    staged.connectionGraph = std::make_unique<CONNECTION_GRAPH>( aSchematic );

    /*
     * Materialize only child sheets referenced by exactly one proven
     * hierarchical placement.
     *
     * Repeated-sheet instance semantics are not yet established by sch-walk.
     * Ambiguous/repeated cases therefore keep the historical pseudo-symbol.
     */
    std::map<SHEET_ID, size_t> hierarchicalChildUseCount;

    for( const MODEL_PLACEMENT& placement : aModel.placements )
    {
        if( placement.childSheet )
            ++hierarchicalChildUseCount[placement.childSheet->id];
    }

    std::set<PLACEMENT_ID> materializedHierarchyPlacements;

    for( const MODEL_PLACEMENT& placement : aModel.placements )
    {
        if( placement.childSheet
            && hierarchicalChildUseCount[placement.childSheet->id] == 1 )
        {
            materializedHierarchyPlacements.insert( placement.id );
        }
    }


    /*
     * Identify only those child OFFPAGE objects whose electrical identity is
     * proven by a materialized parent hierarchy terminal.
     *
     * Do not match by rendered net name: the outer global-net record is shared
     * by all sheet memberships of the same PADS electrical net.
     *
     * Multiple physical parent terminals are intentionally allowed to resolve
     * to the same child OFFPAGE.  FrontPanel has 134 parent terminals but only
     * 132 distinct child-sheet/global-net associations.
     */
    std::set<const MODEL_LABEL*> hierarchicalOffpageLabels;

    for( const MODEL_PLACEMENT& placement : aModel.placements )
    {
        if( !materializedHierarchyPlacements.contains( placement.id )
            || !placement.childSheet )
        {
            continue;
        }

        for( const PLACED_PIN_REFERENCE& placedPin : placement.pins )
        {
            auto netIt =
                    modelIndex.netsByPlacementPin.find(
                            { placement.id, placedPin.id } );

            if( netIt == modelIndex.netsByPlacementPin.end()
                || !netIt->second )
            {
                continue;
            }

            const MODEL_NET& parentNet = *netIt->second;

            if( !parentNet.globalNetRecordIndex )
            {
                staged.result.diagnostics.push_back(
                        { RPT_SEVERITY_WARNING,
                          parentNet.source,
                          wxS( "hierarchical parent net has no global-net identity; "
                               "child OFFPAGE remains global" ) } );

                continue;
            }

            const MODEL_LABEL* candidate = nullptr;
            size_t             candidateCount = 0;

            for( const MODEL_LABEL* label :
                 MODEL_INDEX::ForSheet(
                         modelIndex.labelsBySheet,
                         placement.childSheet->id ) )
            {
                if( !label
                    || label->kind != MODEL_LABEL_KIND::GLOBAL
                    || !label->globalNetRecordIndex
                    || *label->globalNetRecordIndex
                               != *parentNet.globalNetRecordIndex )
                {
                    continue;
                }

                const bool linksParent =
                        std::ranges::any_of(
                                label->linkedSheets,
                                [&]( const SHEET_REFERENCE& aPeer )
                                {
                                    return aPeer.id
                                           == placement.sheet.id;
                                } );

                if( !linksParent )
                    continue;

                candidate = label;
                ++candidateCount;
            }

            if( candidateCount == 1 )
            {
                hierarchicalOffpageLabels.insert( candidate );
            }
            else
            {
                staged.result.diagnostics.push_back(
                        { RPT_SEVERITY_WARNING,
                          placedPin.source,
                          candidateCount == 0
                                  ? wxS( "hierarchical terminal has no uniquely matching "
                                         "child OFFPAGE; child label remains global" )
                                  : wxS( "hierarchical terminal matches multiple child "
                                         "OFFPAGE objects; child labels remain global" ) } );
            }
        }
    }

    if( aAppendToMe )
        staged.nextPowerOrdinal = PADS_SCH::PADS_SCH_SYMBOL_BUILDER::NextFreePowerOrdinal( aAppendToMe );

    validatePropertyDispositions( aModel, staged.result.diagnostics );

    if( !aAppendToMe && !aModel.worksheets.empty() )
    {
        auto worksheet = std::ranges::find_if( aModel.worksheets,
                                               []( const MODEL_WORKSHEET& aWorksheet )
                                               {
                                                   return aWorksheet.name.text == wxS( "DRW5982" );
                                               } );

        if( worksheet == aModel.worksheets.end() )
            worksheet = aModel.worksheets.begin();

        auto sourceSheet = std::ranges::find( aModel.sheets, worksheet->sheet.id, &MODEL_SHEET::id );

        if( sourceSheet == aModel.sheets.end() )
            THROW_IO_ERROR( FormatParserError( worksheet->source, wxS( "worksheet references an unknown sheet" ) ) );

        const std::string serialized = serializeWorksheet( *worksheet, *sourceSheet );
        auto              embeddedWorksheet = std::make_shared<EMBEDDED_FILES::EMBEDDED_FILE>();
        embeddedWorksheet->name = wxS( "pads_import.kicad_wks" );
        embeddedWorksheet->type = EMBEDDED_FILES::EMBEDDED_FILE::FILE_TYPE::WORKSHEET;
        embeddedWorksheet->decompressedData.assign( serialized.begin(), serialized.end() );

        if( EMBEDDED_FILES::CompressAndEncode( *embeddedWorksheet ) != EMBEDDED_FILES::RETURN_CODE::OK )
            THROW_IO_ERROR( FormatParserError( worksheet->source, wxS( "could not embed the PADS worksheet" ) ) );

        embeddedWorksheet->is_valid = true;
        staged.replacementEmbeddedFiles = std::make_unique<EMBEDDED_FILES>();
        staged.replacementEmbeddedFiles->SetFileAddedCallback( aSchematic->GetEmbeddedFiles()->GetFileAddedCallback() );
        staged.replacementEmbeddedFiles->AddFile( embeddedWorksheet );
        staged.replacementDrawingSheet = embeddedWorksheet->GetLink();
    }

    // A replacement import with SIGPINS needs the existing forest builder
    // even for a single source sheet.  Append imports are left unchanged
    // until destination reference and net-name collisions are handled.
    const bool signalSheetRequested = !aAppendToMe
                                      && ( aModel.version == 0x0006 || aModel.version == 0x0007 )
                                      && !aModel.signalAssignments.empty();
    const bool         multiSheet = aModel.sheets.size() > 1 || signalSheetRequested;
    std::set<wxString> usedFilenames;
    size_t             firstChildPage = 2;

    if( aAppendToMe )
    {
        for( const SCH_SHEET_PATH& path : aSchematic->BuildSheetListSortedByPageNumbers() )
        {
            unsigned long page = 0;

            if( path.GetPageNumber().ToULong( &page ) )
            {
                if( page >= std::numeric_limits<size_t>::max() )
                    THROW_IO_ERROR( wxS( "existing schematic page number leaves no append range" ) );

                firstChildPage = std::max( firstChildPage, static_cast<size_t>( page ) + 1 );
            }
        }

        if( multiSheet && sourceSheets.size() > std::numeric_limits<size_t>::max() - firstChildPage )
            THROW_IO_ERROR( wxS( "imported hierarchy page range overflows" ) );

        staged.appendCache = std::make_unique<SCH_SCREEN>( aSchematic );

        for( const auto& [name, symbol] : aAppendToMe->GetScreen()->GetLibSymbols() )
        {
            if( !symbol )
                THROW_IO_ERROR( wxString::Format( wxS( "destination library cache entry '%s' is null" ), name ) );

            auto clone = std::make_unique<LIB_SYMBOL>( *symbol );
            staged.appendCache->AddLibSymbol( name, std::move( clone ) );
        }

        for( SCH_ITEM* item : aAppendToMe->GetScreen()->Items().OfType( SCH_SHEET_T ) )
        {
            const SCH_SHEET* child = static_cast<const SCH_SHEET*>( item );
            usedFilenames.insert( child->GetField( FIELD_T::SHEET_FILENAME )->GetText().Lower() );
        }
    }

    if( !aAppendToMe )
    {
        if( !multiSheet )
        {
            staged.destinationRoot = aSchematic->GetTopLevelSheet();

            if( !staged.destinationRoot || !staged.destinationRoot->GetScreen() )
                THROW_IO_ERROR( wxS( "cannot replace a schematic without a top-level sheet and screen" ) );

            staged.replacementScreen = std::make_unique<SCH_SCREEN>( aSchematic );
            staged.replacementScreen->SetFileName( aSourcePath );
            SCH_SHEET_PATH rootPath;
            rootPath.push_back( staged.destinationRoot );
            staged.hierarchy.push_back( rootPath );
            staged.replacementCurrentSheet.emplace( rootPath );
            stageSheetContent(
                    staged, modelIndex, *sourceSheets.front(),
                    staged.replacementScreen.get(), rootPath,
                    aModel.version, aModel.subversion );
        }
        else
        {
            staged.topLevelCache =
                    std::make_unique<SCH_SCREEN>( aSchematic );

            std::set<SHEET_ID> representedSourceSheets;

            auto stageTopLevel =
                    [&]( const MODEL_SHEET& sourceSheet )
                    {
                        auto sheet =
                                std::make_unique<SCH_SHEET>( aSchematic );

                        auto* screen = new SCH_SCREEN( aSchematic );

                        sheet->SetScreen( screen );
                        sheet->SyncUuidToScreen();
                        sheet->SetParent( &aSchematic->Root() );

                        sheet->GetField( FIELD_T::SHEET_NAME )
                                ->SetText( sourceSheet.name.text );

                        const wxString filename =
                                sanitizedFilename(
                                        sourceSheet.name.text,
                                        sourceSheet.index,
                                        usedFilenames );

                        sheet->GetField( FIELD_T::SHEET_FILENAME )
                                ->SetText( filename );

                        screen->SetFileName( filename );

                        const wxString pageNumber =
                                wxString::Format(
                                        wxS( "%zu" ),
                                        sourceSheet.index + 1 );

                        screen->SetPageNumber( pageNumber );

                        SCH_SHEET_PATH path;
                        path.push_back( sheet.get() );
                        path.SetPageNumber( pageNumber );

                        staged.hierarchy.push_back( path );

                        if( !staged.replacementCurrentSheet )
                            staged.replacementCurrentSheet.emplace( path );

                        stageSheetTree(
                                staged,
                                modelIndex,
                                sourceSheet,
                                sheet.get(),
                                path,
                                aSchematic,
                                usedFilenames,
                                materializedHierarchyPlacements,
                                hierarchicalOffpageLabels,
                                representedSourceSheets,
                                aModel.version,
                                aModel.subversion );

                        staged.topLevelIndex.insert( sheet.get() );
                        staged.topLevelSheets.push_back( sheet.get() );
                        staged.topLevelOwners.push_back(
                                std::move( sheet ) );
                    };

            /*
             * First build the real PADS forest roots.
             */
            for( const MODEL_SHEET* sourceSheet : sourceSheets )
            {
                if( !sourceSheet->parent )
                    stageTopLevel( *sourceSheet );
            }

            /*
             * Conservative fallback:
             *
             * A sheet that could not be reached through a proven hierarchy
             * relationship remains accessible as an independent top-level
             * sheet instead of being silently discarded.
             */
            for( const MODEL_SHEET* sourceSheet : sourceSheets )
            {
                if( !representedSourceSheets.contains( sourceSheet->id ) )
                    stageTopLevel( *sourceSheet );
            }

            if( signalSheetRequested )
                stageSignalPinsSheet( staged, aModel, modelIndex, aSchematic, usedFilenames );
        }
    }
    else if( !multiSheet )
    {
        const MODEL_SHEET& sourceSheet = *sourceSheets.front();
        SCH_SCREEN*        temporaryScreen = staged.appendCache.get();
        SCH_SHEET_PATH     path;
        path.push_back( aAppendToMe );
        stageSheetContent(
                staged, modelIndex, sourceSheet, temporaryScreen, path,
                aModel.version, aModel.subversion );

        std::vector<SCH_ITEM*> temporaryItems;

        for( SCH_ITEM* item : temporaryScreen->Items() )
            temporaryItems.push_back( item );

        for( SCH_ITEM* item : temporaryItems )
        {
            std::unique_ptr<SCH_ITEM> itemOwner( item );

            // remove() falls back to a full-tree search, so a failure means the screen no longer
            // holds the item and itemOwner is the only thing left that can free it
            if( !temporaryScreen->Items().remove( item ) )
                THROW_IO_ERROR( wxS( "staged append item is missing from its spatial index" ) );

            item->SetParent( aAppendToMe->GetScreen() );
            staged.appendItems.emplace_back( std::move( itemOwner ) );
        }
    }
    else
    {
        SCH_SHEET_PATH rootPath;
        rootPath.push_back( aAppendToMe );

        for( size_t index = 0; index < sourceSheets.size(); ++index )
        {
            const MODEL_SHEET& sourceSheet = *sourceSheets[index];
            VECTOR2I           position( schIUScale.MilsToIU( 500 + static_cast<int>( index % 4 ) * 2500 ),
                                         schIUScale.MilsToIU( 500 + static_cast<int>( index / 4 ) * 2000 ) );
            auto               child = std::make_unique<SCH_SHEET>(
                    aAppendToMe, position, VECTOR2I( schIUScale.MilsToIU( 2000 ), schIUScale.MilsToIU( 1500 ) ) );
            auto childScreen = new SCH_SCREEN( aSchematic );
            child->SetScreen( childScreen );
            child->GetField( FIELD_T::SHEET_NAME )->SetText( sourceSheet.name.text );
            wxString filename = sanitizedFilename( sourceSheet.name.text, index, usedFilenames );
            child->GetField( FIELD_T::SHEET_FILENAME )->SetText( filename );
            childScreen->SetFileName( filename );
            childScreen->SetPageNumber( wxString::Format( wxS( "%zu" ), firstChildPage + index ) );
            SCH_SHEET_PATH childPath( rootPath );
            childPath.push_back( child.get() );
            childPath.SetPageNumber( wxString::Format( wxS( "%zu" ), firstChildPage + index ) );
            stageSheetContent(
                    staged, modelIndex, sourceSheet, childScreen, childPath,
                    aModel.version, aModel.subversion );
            child->SetParent( aAppendToMe->GetScreen() );
            staged.appendItems.emplace_back( std::move( child ) );
        }
    }

    if( aAppendToMe )
    {
        SCH_SHEET_LIST currentHierarchy = aSchematic->Hierarchy();
        staged.hierarchy.assign( currentHierarchy.begin(), currentHierarchy.end() );

        for( SCH_ITEM* item : aAppendToMe->GetScreen()->Items() )
            staged.appendIndex.insert( item );

        for( const std::unique_ptr<SCH_ITEM>& item : staged.appendItems )
        {
            staged.appendIndex.insert( item.get() );

            if( item->Type() == SCH_SHEET_T )
            {
                SCH_SHEET_PATH path;
                path.push_back( aAppendToMe );
                path.push_back( static_cast<SCH_SHEET*>( item.get() ) );
                staged.hierarchy.push_back( path );
            }
        }
    }

    staged.Validate( aAppendToMe != nullptr );
    BUILD_RESULT result = staged.result;
    staged.Commit( aSchematic, aAppendToMe, m_beforeCommit );

    // Verify the stored per-screen values independently of worksheet rendering.
    if( !aAppendToMe && signalSheetRequested )
    {
        for( const SCH_SHEET_PATH& path : aSchematic->Hierarchy() )
        {
            if( const SCH_SCREEN* screen = path.LastScreen() )
            {
                const TITLE_BLOCK& title = screen->GetTitleBlock();
                wxLogMessage( wxS( "PADS TITLEBLOCK file=[%s] title=[%s] date=[%s]" ),
                              screen->GetFileName().c_str(), title.GetTitle().c_str(),
                              title.GetDate().c_str() );
            }
        }
    }

    return result;
}


VECTOR2I PADS_SCH_BINARY_BUILDER::TextSize( const MODEL_TEXT_PRESENTATION& aPresentation )
{
    const double height = toIU( aPresentation.height );

    if( hasSystemFace( aPresentation ) )
    {
        KIFONT::FONT* font = KIFONT::FONT::GetFont( aPresentation.font.text, aPresentation.bold, aPresentation.italic );

        if( font && font->IsOutline() )
        {
            const int size = KiROUND( static_cast<KIFONT::OUTLINE_FONT*>( font )->GetTextSizeForCellHeight( height ) );
            return { size, size };
        }
    }

    // PADS binary schematic Stroke text uses MODEL_TEXT_PRESENTATION
    // dimensions in half-mils.  Keep the binary calibration separate
    // from the historical ASCII schematic importer scale factors.
    //
    // This restores the visual calibration previously used by the
    // binary importer before TextSize() was centralized.
    // Fallback calibrated against actual PADS stroke glyph geometry.
    // Median factors from 742 distinct strings: X=0.5975, Y=0.6563.
    constexpr double PADS_BINARY_STROKE_TEXT_WIDTH_SCALE  = 0.60;
    constexpr double PADS_BINARY_STROKE_TEXT_HEIGHT_SCALE = 0.65625;

    return {
        KiROUND( height * PADS_BINARY_STROKE_TEXT_WIDTH_SCALE ),
        KiROUND( height * PADS_BINARY_STROKE_TEXT_HEIGHT_SCALE )
    };
}

} // namespace PADS_SCH_BINARY
