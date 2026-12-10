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

#include "pads_stroke_font.h"

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>


namespace PADS_COMMON
{
namespace
{

constexpr size_t PADS_HEADER_BYTES = 0x1C;
constexpr size_t PADS_DIRECTORY_ENTRIES = 65536;
constexpr size_t PADS_SENTINEL_OFFSET =
        PADS_HEADER_BYTES + ( PADS_DIRECTORY_ENTRIES - 1 ) * 4;

// PADS Logic glyph offsets are relative to the sentinel entry itself.
// The first record therefore starts at 0x40018 + 4 = 0x4001C.
constexpr size_t PADS_GLYPH_OFFSET_BASE = 0x40018;

constexpr uint16_t PADS_FIRST_CODEPOINT = 0x20;
constexpr uint16_t PADS_LAST_LATIN1_CODEPOINT = 0xFF;
constexpr uint16_t PADS_LATIN1_GLYPH_COUNT =
        PADS_LAST_LATIN1_CODEPOINT - PADS_FIRST_CODEPOINT + 1;

constexpr int PADS_X_UNITS = 96;
constexpr int PADS_Y_UNITS = 96;
constexpr int PADS_BASELINE = 21;


uint16_t readU16( const std::vector<unsigned char>& aData, size_t aOffset )
{
    return static_cast<uint16_t>( aData[aOffset] )
           | static_cast<uint16_t>(
                   static_cast<uint16_t>( aData[aOffset + 1] ) << 8 );
}


uint32_t readU32( const std::vector<unsigned char>& aData, size_t aOffset )
{
    return static_cast<uint32_t>( aData[aOffset] )
           | ( static_cast<uint32_t>( aData[aOffset + 1] ) << 8 )
           | ( static_cast<uint32_t>( aData[aOffset + 2] ) << 16 )
           | ( static_cast<uint32_t>( aData[aOffset + 3] ) << 24 );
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


using GLYPH_RECORD = std::pair<uint16_t, uint32_t>;


bool validateRecord( const std::vector<unsigned char>& aData,
                     size_t aStart, size_t aEnd )
{
    // uint16_t advance followed by at least the 0xFF terminator.
    if( aStart + 3 > aEnd || aEnd > aData.size() )
        return false;

    size_t pos = aStart + 2;

    while( pos < aEnd )
    {
        const uint8_t value = aData[pos++];

        if( value == 0xFF )
            return pos == aEnd;

        if( value == 0xFE )
            continue;

        // Coordinate pair.
        if( value > 128 || pos >= aEnd )
            return false;

        const uint8_t y = aData[pos++];

        if( y > 96 )
            return false;
    }

    return false;
}


bool collectRecords( const std::vector<unsigned char>& aData,
                     std::vector<GLYPH_RECORD>& aRecords )
{
    if( aData.size() < PADS_GLYPH_OFFSET_BASE + 4 )
        return false;

    // PADS font family/version signature.  Do not apply Romansim header rules.
    if( readU16( aData, 0x00 ) != 0x2267
        || readU16( aData, 0x02 ) != 0x0101 )
    {
        return false;
    }

    // Final 32-bit directory entry is the validated sentinel.
    if( readU32( aData, PADS_SENTINEL_OFFSET ) != 0x0000FFFF )
        return false;

    aRecords.clear();

    for( uint32_t code = 0;
         code < PADS_DIRECTORY_ENTRIES - 1;
         ++code )
    {
        const uint32_t offset =
                readU32(
                        aData,
                        PADS_HEADER_BYTES
                                + static_cast<size_t>( code ) * 4 );

        if( offset == 0 )
            continue;

        if( offset < 4
            || PADS_GLYPH_OFFSET_BASE + offset >= aData.size() )
        {
            return false;
        }

        if( !aRecords.empty()
            && offset <= aRecords.back().second )
        {
            return false;
        }

        aRecords.emplace_back(
                static_cast<uint16_t>( code ),
                offset );
    }

    if( aRecords.empty() || aRecords.front().second != 4 )
        return false;

    for( size_t i = 0; i < aRecords.size(); ++i )
    {
        const size_t start =
                PADS_GLYPH_OFFSET_BASE
                + aRecords[i].second;

        const size_t end =
                i + 1 < aRecords.size()
                        ? PADS_GLYPH_OFFSET_BASE
                                  + aRecords[i + 1].second
                        : aData.size();

        if( !validateRecord( aData, start, end ) )
            return false;
    }

    return true;
}


bool recordBounds( const std::vector<GLYPH_RECORD>& aRecords,
                   uint16_t aCode,
                   size_t aDataSize,
                   size_t& aStart,
                   size_t& aEnd )
{
    auto it =
            std::lower_bound(
                    aRecords.begin(),
                    aRecords.end(),
                    aCode,
                    []( const GLYPH_RECORD& aRecord,
                        uint16_t aValue )
                    {
                        return aRecord.first < aValue;
                    } );

    if( it == aRecords.end() || it->first != aCode )
        return false;

    aStart =
            PADS_GLYPH_OFFSET_BASE
            + it->second;

    auto next = std::next( it );

    aEnd =
            next != aRecords.end()
                    ? PADS_GLYPH_OFFSET_BASE
                              + next->second
                    : aDataSize;

    return true;
}

} // namespace


bool ConvertPadsLogicStrokeFont(
        const std::vector<unsigned char>& aSource,
        std::vector<char>& aConverted )
{
    std::vector<GLYPH_RECORD> records;

    if( !collectRecords( aSource, records ) )
        return false;

    static constexpr char FONT_NAME[] =
            "PADS Logic Stroke";

    aConverted.clear();

    aConverted.insert(
            aConverted.end(),
            { 'K', 'I', 'C', 'A', 'D', 'S', 'F', '1' } );

    appendU16(
            aConverted,
            sizeof( FONT_NAME ) - 1 );

    appendU16( aConverted, PADS_FIRST_CODEPOINT );
    appendU16( aConverted, PADS_LATIN1_GLYPH_COUNT );
    appendU16( aConverted, PADS_X_UNITS );
    appendU16( aConverted, PADS_Y_UNITS );

    aConverted.insert(
            aConverted.end(),
            FONT_NAME,
            FONT_NAME + sizeof( FONT_NAME ) - 1 );

    for( uint16_t code = PADS_FIRST_CODEPOINT;
         code <= PADS_LAST_LATIN1_CODEPOINT;
         ++code )
    {
        size_t start = 0;
        size_t end = 0;

        if( !recordBounds(
                    records,
                    code,
                    aSource.size(),
                    start,
                    end ) )
        {
            // 0x80..0x9F are the C1 control range and are undefined in
            // the validated PADS font.  KICADSF1 uses a contiguous
            // code-point table, so retain zero-width empty slots for
            // these non-printing characters.
            if( code >= 0x80 && code <= 0x9F )
            {
                appendU16( aConverted, 0 );
                appendU16( aConverted, 0 );
                continue;
            }

            return false;
        }

        const uint16_t advance =
                readU16( aSource, start );

        std::vector<
                std::vector<
                        std::pair<int16_t, int16_t>>>
                strokes;

        std::vector<std::pair<int16_t, int16_t>>
                current;

        size_t pos = start + 2;
        bool terminated = false;

        while( pos < end )
        {
            const uint8_t value =
                    aSource[pos++];

            if( value == 0xFF )
            {
                if( !current.empty() )
                    strokes.push_back(
                            std::move( current ) );

                terminated = true;
                break;
            }

            if( value == 0xFE )
            {
                if( !current.empty() )
                {
                    strokes.push_back(
                            std::move( current ) );

                    current.clear();
                }

                continue;
            }

            if( pos >= end )
                return false;

            const uint8_t rawX = value;
            const uint8_t rawY =
                    aSource[pos++];

            if( rawX > 128 || rawY > 96 )
                return false;

            current.emplace_back(
                    static_cast<int16_t>( rawX ),
                    static_cast<int16_t>(
                            PADS_BASELINE
                            - static_cast<int>( rawY ) ) );
        }

        if( !terminated || pos != end )
            return false;

        appendU16( aConverted, advance );

        appendU16(
                aConverted,
                static_cast<uint16_t>(
                        strokes.size() ) );

        for( const auto& stroke : strokes )
        {
            appendU16(
                    aConverted,
                    static_cast<uint16_t>(
                            stroke.size() ) );

            for( const auto& point : stroke )
            {
                appendI16(
                        aConverted,
                        point.first );

                appendI16(
                        aConverted,
                        point.second );
            }
        }
    }

    return true;
}

} // namespace PADS_COMMON
