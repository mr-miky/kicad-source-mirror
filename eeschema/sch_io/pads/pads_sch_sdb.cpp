/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "pads_sch_sdb.h"

#include <cstring>

#include <ki_exception.h>

namespace PADS_SCH_BINARY
{

namespace
{

    constexpr uint8_t  MAGIC1 = 0xFE;
    constexpr uint16_t VERSION_4 = 0x0004;
    constexpr uint16_t VERSION_5 = 0x0005;
    constexpr uint16_t VERSION_6 = 0x0006;
    constexpr uint16_t VERSION_7 = 0x0007;
    constexpr uint16_t VERSION_8 = 0x0008;
    constexpr uint16_t VERSION_9 = 0x0009;
    constexpr uint16_t VERSION_12 = 0x000C;
    constexpr uint16_t VERSION_13 = 0x000D;
    constexpr size_t   HEADER_SIZE = 0x20;
    constexpr size_t   POOL_COUNT = 20;
    constexpr size_t   POOL_SIZE = 28;
    constexpr size_t   POOL_OFFSET = HEADER_SIZE;
    constexpr size_t   PAYLOAD_OFFSET = POOL_OFFSET + POOL_COUNT * POOL_SIZE;
    constexpr size_t   FOOTER_SIZE = 42;
    constexpr char     FOOTER_GUID[] = "{F4997D70-AF8A-11D0-A373-000000000000}";
    constexpr size_t   FOOTER_GUID_SIZE = 38;
    constexpr uint32_t DATABASE_CONTROLLER = 0x24;
    constexpr size_t   SHEET_HEADER_SIZE = 20;
    constexpr size_t   SHEET_POOL_COUNT = 24;
    constexpr size_t   SHEET_POOL_SIZE = 28;
    constexpr size_t   SHEET_SERIALIZED_POOL_COUNT = 23;
    constexpr size_t   SHEET_POOL_COUNT_OFFSET = 12;
    constexpr size_t   SHEET_POOL_USED_BYTES_OFFSET = 16;
    constexpr size_t   SHEET_POOL_ALLOCATED_BYTES_OFFSET = 8;
    constexpr size_t   FIRST_OLE_FIXED_STATE_SIZE = 18;
    constexpr size_t   BETWEEN_OLE_TRAILER_SIZE = 0x66;
    constexpr size_t   FINAL_OLE_TRAILER_SIZE = 0x4E;
    constexpr size_t   CFB_HEADER_SIZE = 512;
    constexpr uint8_t  MFC_CLASS_MARKER[] = { 0xFF, 0xFF, 0x01, 0x00 };
    constexpr char     OLE_ITEM_CLASS_NAME[] = "CPowerPCBCntrItem";
    constexpr uint8_t  CFB_MAGIC[] = { 0xD0, 0xCF, 0x11, 0xE0, 0xA1, 0xB1, 0x1A, 0xE1 };
    constexpr uint8_t  CFB_ZERO_CLSID[16] = {};
    constexpr uint8_t  CFB_BYTE_ORDER[] = { 0xFE, 0xFF };
    constexpr uint8_t  CFB_ZERO_PADDING[6] = {};

    constexpr size_t POOL_ALLOCATED_BYTES_OFFSET = 4;
    constexpr size_t POOL_COUNT_OFFSET = 8;
    constexpr size_t POOL_USED_BYTES_OFFSET = 12;
    constexpr size_t POOL_HANDLE_OFFSET = 16;

    size_t outerPoolCount( uint16_t aVersion )
    {
        // Legacy PADS Logic v0x0009 predates outer controller 20.
        return aVersion == VERSION_9 ? 19 : POOL_COUNT;
    }

} // namespace


bool PADS_SCH_SDB::HasFamilyMagic( const std::vector<uint8_t>& aBytes )
{
    return PADS_IO::HasSdbMagic( aBytes, MAGIC1 );
}


bool PADS_SCH_SDB::IsSupportedVersion( uint16_t aVersion )
{
    return ( aVersion >= VERSION_4 && aVersion <= VERSION_9 )
           || aVersion == VERSION_12 || aVersion == VERSION_13;
}


void PADS_SCH_SDB::Load( std::vector<uint8_t> aBytes )
{
    m_data = std::move( aBytes );
    m_version = m_data.size() >= 4 ? m_cursor.U16At( 2 ) : 0;
    m_pools = {};
    m_blocks.clear();
    m_oleItems.clear();
    m_payloadOffset = 0;
    m_footerOffset = 0;

    if( m_version == VERSION_4 || m_version == VERSION_5 )
    {
        parseEarlyLegacy();
        return;
    }

    if( m_version >= VERSION_6 && m_version <= VERSION_8 )
    {
        parseMiddleLegacy();
        return;
    }

    parseHeader();
    parseDirectory();
    verifyFooter();
    parseBlocks();
}



void PADS_SCH_SDB::parseEarlyLegacy()
{
    if( m_data.size() < 24 )
        throwAt( m_data.size(), wxS( "file too small for early PADS Logic header" ) );

    if( m_data[0] != 0x00 || m_data[1] != MAGIC1 )
        throwAt( 0, wxS( "invalid PADS Logic binary magic" ) );

    size_t outerDirectory = 0;
    size_t outerCount = 0;

    if( m_version == VERSION_4 )
    {
        const uint32_t anchor = m_cursor.U32At( 8 );
        const uint32_t prefixStart = m_cursor.U32At( 12 );
        const uint16_t prefixCount1 = m_cursor.U16At( 16 );
        const uint16_t prefixCount2 = m_cursor.U16At( 18 );
        const uint16_t prefixWidth = m_cursor.U16At( 20 );

        if( prefixStart < 24 || prefixStart > anchor
            || anchor > m_data.size() || m_data.size() - anchor < 16 )
        {
            throwAt( 8, wxS( "invalid v4 prefix offsets" ) );
        }

        if( prefixCount1 != prefixCount2
            || uint64_t( prefixStart ) + uint64_t( prefixCount1 ) * prefixWidth != anchor )
        {
            throwAt( 16, wxS( "v4 prefix layout does not match stored count/width" ) );
        }

        outerDirectory = anchor + 16;
        outerCount = 9;
    }
    else
    {
        outerDirectory = 24;
        outerCount = 11;
    }

    constexpr size_t descriptorBytes = 16;

    if( outerDirectory > m_data.size()
        || outerCount > ( m_data.size() - outerDirectory ) / descriptorBytes )
    {
        throwAt( outerDirectory, wxS( "early outer directory leaves file" ) );
    }

    size_t payload = outerDirectory + outerCount * descriptorBytes;
    std::array<size_t, 20> poolOffsets{};

    for( size_t i = 0; i < outerCount; ++i )
    {
        const size_t descriptor = outerDirectory + i * descriptorBytes;
        const uint32_t capacity = m_cursor.U32At( descriptor );
        const uint32_t count = m_cursor.U32At( descriptor + 4 );
        const uint32_t used = m_cursor.U32At( descriptor + 8 );
        const uint32_t opaque = m_cursor.U32At( descriptor + 12 );

        if( used > capacity )
            throwAt( descriptor + 8, wxS( "early pool serialized bytes exceed allocation" ) );

        const bool metadata = i == 0;

        if( !metadata )
        {
            if( count == 0 )
            {
                if( used != 0 )
                    throwAt( descriptor + 8, wxS( "early empty pool has serialized bytes" ) );
            }
            else if( used == 0 || used % count != 0 )
            {
                throwAt( descriptor + 8, wxS( "early pool has nonintegral record stride" ) );
            }

            if( payload > m_data.size() || used > m_data.size() - payload )
                throwAt( descriptor + 8, wxS( "early pool payload leaves file" ) );

            poolOffsets[i] = payload;
            payload += used;
        }

        m_pools[i].allocatedBytes = capacity;
        m_pools[i].count = count;
        m_pools[i].usedBytes = used;
        m_pools[i].handle = opaque;
    }

    m_payloadOffset = outerDirectory;
    const size_t outerEnd = payload;

    m_blocks.push_back(
            { SCH_SDB_BLOCK_KIND::FIXED_CONTROLLER, -1,
              outerDirectory, outerEnd - outerDirectory,
              static_cast<uint32_t>( outerCount ), 0 } );

    if( m_pools[3].usedBytes != uint64_t( m_pools[3].count ) * 32 )
        throwAt( outerDirectory + 3 * descriptorBytes + 8,
                 wxS( "early sheet-index pool is not 32-byte records" ) );

    size_t offset = outerEnd;

    for( uint32_t sheet = 0; sheet < m_pools[3].count; ++sheet )
    {
        const size_t sheetRecord = poolOffsets[3] + size_t( sheet ) * 32;
        const uint32_t sheetStart = m_cursor.U32At( sheetRecord );
        const uint32_t sheetBytes = m_cursor.U32At( sheetRecord + 4 );

        if( sheetStart != offset )
            throwAt( sheetRecord, wxS( "early sheet start does not follow previous payload" ) );

        constexpr size_t localCount = 23;
        constexpr size_t localDescriptorBytes = 16;

        if( sheetBytes < localCount * localDescriptorBytes
            || sheetStart > m_data.size()
            || sheetBytes > m_data.size() - sheetStart )
        {
            throwAt( sheetRecord + 4, wxS( "early sheet extent leaves file" ) );
        }

        size_t localPayload = sheetStart + localCount * localDescriptorBytes;

        for( size_t controller = 0; controller < localCount; ++controller )
        {
            const size_t descriptor =
                    sheetStart + controller * localDescriptorBytes;

            const uint32_t capacity = m_cursor.U32At( descriptor );
            const uint32_t count = m_cursor.U32At( descriptor + 4 );
            const uint32_t used = m_cursor.U32At( descriptor + 8 );

            if( used > capacity )
                throwAt( descriptor + 8,
                         wxS( "early sheet pool serialized bytes exceed allocation" ) );

            if( count == 0 )
            {
                if( used != 0 )
                    throwAt( descriptor + 8,
                             wxS( "early empty sheet pool has serialized bytes" ) );
            }
            else if( used == 0 || used % count != 0 )
            {
                throwAt( descriptor + 8,
                         wxS( "early sheet pool has nonintegral record stride" ) );
            }

            if( localPayload > sheetStart + sheetBytes
                || used > sheetStart + sheetBytes - localPayload )
            {
                throwAt( descriptor + 8,
                         wxS( "early sheet pool leaves declared sheet extent" ) );
            }

            localPayload += used;
        }

        if( localPayload != sheetStart + sheetBytes )
            throwAt( sheetRecord + 4,
                     wxS( "early sheet payload does not consume declared extent" ) );

        m_blocks.push_back(
                { SCH_SDB_BLOCK_KIND::SHEET, static_cast<int>( sheet ),
                  sheetStart, sheetBytes, localCount, 0 } );

        offset = localPayload;
    }

    if( offset != m_data.size() )
        throwAt( offset, wxS( "unaccounted bytes after early schematic sheets" ) );

    m_footerOffset = m_data.size();
}


void PADS_SCH_SDB::parseMiddleLegacy()
{
    if( m_data.size() < 82 )
        throwAt( m_data.size(), wxS( "file too small for legacy PADS Logic container" ) );

    if( m_data[0] != 0x00 || m_data[1] != MAGIC1 )
        throwAt( 0, wxS( "invalid PADS Logic binary magic" ) );

    constexpr size_t footerBytes = 46;

    m_footerOffset = m_data.size() - footerBytes;

    if( m_cursor.U32At( m_footerOffset ) != 0 )
        throwAt( m_footerOffset, wxS( "legacy footer prefix is not zero" ) );

    for( size_t i = 0; i < FOOTER_GUID_SIZE; ++i )
    {
        if( m_data[m_footerOffset + 4 + i]
            != static_cast<uint8_t>( FOOTER_GUID[i] ) )
        {
            throwAt( m_footerOffset + 4 + i,
                     wxS( "legacy footer GUID mismatch" ) );
        }
    }

    if( m_cursor.U32At( m_footerOffset + 42 ) != m_footerOffset )
        throwAt( m_footerOffset + 42,
                 wxS( "legacy footer boundary pointer mismatch" ) );

    static constexpr uint32_t outer6[] =
            { 28, 1, 1, 48, 2, 4, 16, 4, 24, 16, 1 };

    static constexpr uint32_t outer7[] =
            { 28, 1, 1, 48, 2, 4, 16, 4, 72, 16, 1 };

    static constexpr uint32_t outer8[] =
            { 28, 1, 1, 48, 2, 4, 24, 4, 80, 16, 1,
              12, 72, 4, 32, 24, 24, 24, 8 };

    static constexpr uint32_t local6[] =
            { 4,24,1,76,6,6,14,88,14,76,12,6,
              52,5,1,112,8,14,36,8,28,32,4,28 };

    static constexpr uint32_t local7[] =
            { 4,28,1,80,6,6,14,88,14,76,12,6,
              52,5,1,120,8,20,40,12,32,36,8,36 };

    static constexpr uint32_t local8[] =
            { 4,28,1,80,6,6,14,92,26,76,12,8,
              52,8,1,128,12,20,44,12,32,40,8,40 };

    const uint32_t* outerStrides = nullptr;
    size_t outerCount = 0;
    const uint32_t* localStrides = nullptr;
    size_t localCount = 24;

    switch( m_version )
    {
    case VERSION_6:
        outerStrides = outer6;
        outerCount = std::size( outer6 );
        localStrides = local6;
        break;

    case VERSION_7:
        outerStrides = outer7;
        outerCount = std::size( outer7 );
        localStrides = local7;
        break;

    case VERSION_8:
        outerStrides = outer8;
        outerCount = std::size( outer8 );
        localStrides = local8;
        break;

    default:
        throwAt( 2, wxS( "internal legacy version dispatch failure" ) );
    }

    constexpr size_t directoryStart = 36;
    constexpr size_t descriptorBytes = 28;

    if( directoryStart + outerCount * descriptorBytes > m_footerOffset )
        throwAt( directoryStart,
                 wxS( "legacy outer directory leaves schematic payload" ) );

    size_t payload = directoryStart + outerCount * descriptorBytes;
    std::array<size_t, 20> poolOffsets{};

    for( size_t i = 0; i < outerCount; ++i )
    {
        const size_t descriptor = directoryStart + i * descriptorBytes;
        const uint32_t capacity = m_cursor.U32At( descriptor );
        const uint32_t count = m_cursor.U32At( descriptor + 4 );
        const uint32_t used = m_cursor.U32At( descriptor + 8 );
        const uint32_t strideRaw = m_cursor.U32At( descriptor + 24 );

        if( strideRaw != outerStrides[i] )
            throwAt( descriptor + 24,
                     wxS( "legacy outer controller stride mismatch" ) );

        if( used > capacity )
            throwAt( descriptor + 8,
                     wxS( "legacy outer pool serialized bytes exceed allocation" ) );

        if( i != 0 && uint64_t( count ) * outerStrides[i] != used )
            throwAt( descriptor + 8,
                     wxS( "legacy outer pool count/stride mismatch" ) );

        if( i != 0 )
        {
            if( payload > m_footerOffset || used > m_footerOffset - payload )
                throwAt( descriptor + 8,
                         wxS( "legacy outer pool leaves schematic payload" ) );

            poolOffsets[i] = payload;
            payload += used;
        }

        m_pools[i].allocatedBytes = capacity;
        m_pools[i].count = count;
        m_pools[i].usedBytes = used;
        m_pools[i].handle = m_cursor.U32At( descriptor + 12 );
    }

    m_payloadOffset = directoryStart;
    const size_t outerEnd = payload;

    m_blocks.push_back(
            { SCH_SDB_BLOCK_KIND::FIXED_CONTROLLER, -1,
              directoryStart, outerEnd - directoryStart,
              static_cast<uint32_t>( outerCount ), 0 } );

    if( m_pools[3].usedBytes != uint64_t( m_pools[3].count ) * 48 )
        throwAt( directoryStart + 3 * descriptorBytes + 8,
                 wxS( "legacy sheet-index pool is not 48-byte records" ) );

    size_t offset = outerEnd;

    for( uint32_t sheet = 0; sheet < m_pools[3].count; ++sheet )
    {
        const size_t sheetRecord = poolOffsets[3] + size_t( sheet ) * 48;
        const uint32_t sheetStart = m_cursor.U32At( sheetRecord );
        const uint32_t sheetBytes = m_cursor.U32At( sheetRecord + 4 );

        if( sheetStart != offset )
            throwAt( sheetRecord,
                     wxS( "legacy sheet start does not follow previous payload" ) );

        if( sheetStart > m_footerOffset
            || sheetBytes > m_footerOffset - sheetStart
            || sheetBytes < localCount * descriptorBytes )
        {
            throwAt( sheetRecord + 4,
                     wxS( "legacy sheet extent leaves schematic payload" ) );
        }

        size_t localPayload = sheetStart + localCount * descriptorBytes;

        for( size_t controller = 0; controller < localCount; ++controller )
        {
            const size_t descriptor =
                    sheetStart + controller * descriptorBytes;

            const uint32_t capacity = m_cursor.U32At( descriptor );
            const uint32_t count = m_cursor.U32At( descriptor + 4 );
            const uint32_t used = m_cursor.U32At( descriptor + 8 );
            const uint32_t strideRaw = m_cursor.U32At( descriptor + 24 );
            const uint32_t stride =
                    m_version == VERSION_7 ? strideRaw & 0xFFFF : strideRaw;

            if( stride != localStrides[controller] )
                throwAt( descriptor + 24,
                         wxS( "legacy sheet controller stride mismatch" ) );

            if( used > capacity
                || uint64_t( count ) * localStrides[controller] != used )
            {
                throwAt( descriptor + 8,
                         wxS( "legacy sheet pool count/stride mismatch" ) );
            }

            if( localPayload > sheetStart + sheetBytes
                || used > sheetStart + sheetBytes - localPayload )
            {
                throwAt( descriptor + 8,
                         wxS( "legacy sheet pool leaves declared sheet extent" ) );
            }

            localPayload += used;
        }

        if( localPayload != sheetStart + sheetBytes )
            throwAt( sheetRecord + 4,
                     wxS( "legacy sheet payload does not consume declared extent" ) );

        m_blocks.push_back(
                { SCH_SDB_BLOCK_KIND::SHEET, static_cast<int>( sheet ),
                  sheetStart, sheetBytes,
                  static_cast<uint32_t>( localCount ), 0,
                  sheetRecord } );

        offset = localPayload;
    }

    if( offset != m_footerOffset )
        throwAt( offset,
                 wxS( "unaccounted bytes before legacy schematic footer" ) );
}


void PADS_SCH_SDB::parseHeader()
{
    if( m_data.size() < 2 )
        throwAt( m_data.size(), "file too small for PADS Logic binary magic" );

    if( m_data[0] != 0x00 )
        throwAt( 0, "invalid PADS Logic binary magic" );

    if( m_data[1] != MAGIC1 )
        throwAt( 1, "invalid PADS Logic binary magic" );

    if( m_data.size() < 4 )
        throwAt( m_data.size(), "file too small for PADS Logic binary version" );

    if( !IsSupportedVersion( m_version ) )
        throwAt( 2, "unsupported PADS Logic binary version" );

    if( m_data.size() < HEADER_SIZE )
        throwAt( m_data.size(), "file too small for PADS Logic binary header" );

    uint16_t expectedRevision = m_version == VERSION_12 ? 1 : 0;

    if( m_cursor.U16At( 4 ) != expectedRevision )
        throwAt( 4, "invalid version-specific PADS Logic format flags" );

    m_payloadOffset = POOL_OFFSET + outerPoolCount( m_version ) * POOL_SIZE;
}


void PADS_SCH_SDB::parseDirectory()
{
    if( m_data.size() < m_payloadOffset )
        throwAt( m_data.size(), "file too small for PADS Logic pool directory" );

    for( size_t i = 0; i < outerPoolCount( m_version ); ++i )
    {
        size_t              offset = POOL_OFFSET + i * POOL_SIZE;
        PADS_IO::SDB_RECORD record( m_cursor, offset );
        SCH_SDB_POOL&       pool = m_pools[i];

        pool.allocatedBytes = record.U32( POOL_ALLOCATED_BYTES_OFFSET );
        pool.count = record.U32( POOL_COUNT_OFFSET );
        pool.usedBytes = record.U32( POOL_USED_BYTES_OFFSET );
        pool.handle = record.U32( POOL_HANDLE_OFFSET );

        if( m_version == VERSION_13 && i != 0 )
        {
            // V000D native descriptor starts four bytes after
            // the legacy directory window.
            const size_t nativeDescriptor = offset + 4;
            const uint32_t stride =
                    m_cursor.U32At( nativeDescriptor + 0x18 );

            if( static_cast<uint64_t>( pool.count ) * stride
                != pool.usedBytes )
            {
                throwAt( nativeDescriptor + 0x18,
                         "V000D outer controller stride mismatch" );
            }
        }

        if( pool.usedBytes > pool.allocatedBytes )
            throwAt( offset + POOL_USED_BYTES_OFFSET, "pool serialized bytes exceed allocation" );

        if( pool.count == 0 && pool.usedBytes != 0 )
            throwAt( offset + POOL_USED_BYTES_OFFSET, "empty pool has serialized bytes" );
    }
}


void PADS_SCH_SDB::verifyFooter()
{
    if( m_data.size() < m_payloadOffset + FOOTER_SIZE )
        throwAt( m_data.size(), "file too small for PADS Logic binary footer" );

    m_footerOffset = m_data.size() - FOOTER_SIZE;

    if( std::optional<PADS_IO::SDB_FOOTER_ERROR> error =
                PADS_IO::CheckSdbFooter( m_data, m_footerOffset, FOOTER_GUID, FOOTER_GUID_SIZE ) )
    {
        throwAt( error->offset, error->detail );
    }

    size_t backPointerOffset = m_footerOffset + FOOTER_GUID_SIZE;

    if( m_cursor.U32At( backPointerOffset ) < m_payloadOffset )
        throwAt( backPointerOffset, "container-item back-pointer precedes schematic payload" );
}


void PADS_SCH_SDB::parseBlocks()
{
    auto checkedAdd = [this]( size_t aBase, size_t aBytes, size_t aSourceOffset, const wxString& aDetail )
    {
        if( aBase > m_footerOffset || aBytes > m_footerOffset - aBase )
            throwAt( aSourceOffset, aDetail );

        return aBase + aBytes;
    };

    auto requireBytes = [this]( size_t aOffset, const auto& aExpected, size_t aBytes, const wxString& aDetail )
    {
        for( size_t i = 0; i < aBytes; ++i )
        {
            if( m_data[aOffset + i] != static_cast<uint8_t>( aExpected[i] ) )
                throwAt( aOffset + i, aDetail );
        }
    };

    size_t offset = m_payloadOffset;

    const uint32_t firstOrdinal = m_version == VERSION_9 ? 0x08 : DATABASE_CONTROLLER;

    if( m_cursor.U32At( offset ) != firstOrdinal )
        throwAt( offset, m_version == VERSION_13
                         ? "invalid V000D Outer19 record stride"
                         : "invalid first schematic controller ordinal" );

    size_t outerStart = offset;
    size_t outerEnd = checkedAdd( offset, 4, offset, "controller ordinal extends past footer" );

    for( size_t i = 1; i < m_pools.size(); ++i )
    {
        size_t source = POOL_OFFSET + i * POOL_SIZE + POOL_USED_BYTES_OFFSET;
        size_t blockEnd =
                checkedAdd( outerEnd, m_pools[i].usedBytes, source, "controller payload extends past footer" );

        outerEnd = blockEnd;
    }

    m_blocks.push_back( { SCH_SDB_BLOCK_KIND::FIXED_CONTROLLER, static_cast<int>( firstOrdinal ), outerStart,
                          outerEnd - outerStart, outerPoolCount( m_version ) - 1, 0 } );

    offset = outerEnd;

    uint32_t         sheetCount = m_pools[3].count;
    constexpr size_t minimumSheetBytes = SHEET_HEADER_SIZE + SHEET_POOL_COUNT * SHEET_POOL_SIZE;
    size_t           sheetCountOffset = POOL_OFFSET + 3 * POOL_SIZE + POOL_COUNT_OFFSET;

    if( sheetCount > ( m_footerOffset - offset ) / minimumSheetBytes )
        throwAt( sheetCountOffset, "sheet count extent exceeds schematic payload" );

    for( uint32_t sheet = 0; sheet < sheetCount; ++sheet )
    {
        size_t sheetStart = offset;
        size_t descriptors =
                checkedAdd( sheetStart, SHEET_HEADER_SIZE, sheetStart, "sheet header extends past footer" );

        if( m_cursor.U32At( sheetStart ) != SHEET_HEADER_SIZE || m_cursor.U32At( sheetStart + 4 ) != 5
            || m_cursor.U32At( sheetStart + 8 ) != SHEET_HEADER_SIZE )
        {
            throwAt( sheetStart, "invalid sheet database header" );
        }

        offset = checkedAdd( descriptors, SHEET_POOL_COUNT * SHEET_POOL_SIZE, descriptors,
                             "sheet controller directory extends past footer" );

        for( size_t i = 0; i < SHEET_SERIALIZED_POOL_COUNT; ++i )
        {
            size_t   descriptor = descriptors + i * SHEET_POOL_SIZE;
            uint32_t allocatedBytes = m_cursor.U32At( descriptor + SHEET_POOL_ALLOCATED_BYTES_OFFSET );
            uint32_t count = m_cursor.U32At( descriptor + SHEET_POOL_COUNT_OFFSET );
            uint32_t usedBytes = m_cursor.U32At( descriptor + SHEET_POOL_USED_BYTES_OFFSET );

            if( m_version == VERSION_13 )
            {
                // V000D native local descriptor starts eight
                // bytes after the legacy directory window.
                const size_t nativeDescriptor = descriptor + 8;
                const uint32_t stride =
                        m_cursor.U32At( nativeDescriptor + 0x18 );

                if( static_cast<uint64_t>( count ) * stride
                    != usedBytes )
                {
                    throwAt( nativeDescriptor + 0x18,
                             "V000D local controller stride mismatch" );
                }
            }

            if( usedBytes > allocatedBytes )
                throwAt( descriptor + SHEET_POOL_USED_BYTES_OFFSET, "sheet pool serialized bytes exceed allocation" );

            if( count == 0 && usedBytes != 0 )
                throwAt( descriptor + SHEET_POOL_USED_BYTES_OFFSET, "empty sheet pool has serialized bytes" );

            offset = checkedAdd( offset, usedBytes, descriptor + SHEET_POOL_USED_BYTES_OFFSET,
                                 "sheet controller payload extends past footer" );
        }

        m_blocks.push_back( { SCH_SDB_BLOCK_KIND::SHEET, static_cast<int>( sheet ), sheetStart, offset - sheetStart,
                              SHEET_SERIALIZED_POOL_COUNT, 0 } );
    }

    size_t backPointerOffset = m_footerOffset + FOOTER_GUID_SIZE;

    if( m_cursor.U32At( backPointerOffset ) != offset )
        throwAt( backPointerOffset, "container-item back-pointer overlaps derived schematic blocks" );

    uint32_t containerItemCount = m_cursor.U32At( offset );
    size_t   containerItemCountOffset = offset;
    offset = checkedAdd( offset, 4, containerItemCountOffset, "embedded OLE item count extends past footer" );
    m_blocks.push_back( { SCH_SDB_BLOCK_KIND::FOOTER_AUX, -1, containerItemCountOffset, 4, containerItemCount, 4 } );

    if( containerItemCount == 0 )
    {
        if( offset != m_footerOffset )
            throwAt( offset, "unowned bytes before schematic footer" );

        return;
    }

    constexpr size_t firstItemFrameSize = 6 + FIRST_OLE_FIXED_STATE_SIZE + 4;
    constexpr size_t finalItemMinimum = firstItemFrameSize + FINAL_OLE_TRAILER_SIZE;
    size_t           remainingItemBytes = m_footerOffset - offset;
    uint64_t minimumItemBytes = finalItemMinimum + uint64_t( containerItemCount - 1 ) * BETWEEN_OLE_TRAILER_SIZE;

    // A u32 item count times the 0x66-byte trailer is bounded well below uint64_t.
    if( minimumItemBytes > remainingItemBytes )
    {
        throwAt( containerItemCountOffset, "embedded OLE item count exceeds schematic payload" );
    }

    size_t itemStart = offset;
    requireBytes( itemStart, MFC_CLASS_MARKER, std::size( MFC_CLASS_MARKER ), "invalid embedded OLE MFC class marker" );
    uint16_t classNameLength = m_cursor.U16At( itemStart + 4 );

    if( classNameLength != std::size( OLE_ITEM_CLASS_NAME ) - 1 )
        throwAt( itemStart + 4, "invalid embedded OLE MFC class name length" );

    size_t lengthOffset = checkedAdd( itemStart, 6, itemStart, "OLE item class header extends past footer" );
    lengthOffset =
            checkedAdd( lengthOffset, classNameLength, itemStart + 4, "OLE item class name extends past footer" );
    requireBytes( itemStart + 6, OLE_ITEM_CLASS_NAME, classNameLength, "invalid embedded OLE MFC class name" );
    lengthOffset =
            checkedAdd( lengthOffset, FIRST_OLE_FIXED_STATE_SIZE, lengthOffset, "OLE item state extends past footer" );
    size_t firstCfbOffset = checkedAdd( lengthOffset, 4, lengthOffset, "OLE item length extends past footer" );
    m_blocks.push_back( { SCH_SDB_BLOCK_KIND::FOOTER_AUX, -1, itemStart, firstCfbOffset - itemStart, 1, 0 } );

    for( uint32_t item = 0; item < containerItemCount; ++item )
    {
        uint32_t cfbBytes = m_cursor.U32At( lengthOffset );

        if( cfbBytes < CFB_HEADER_SIZE )
            throwAt( lengthOffset, "embedded OLE CFB is smaller than its structural header" );

        size_t cfbOffset = checkedAdd( lengthOffset, 4, lengthOffset, "OLE item length extends past footer" );
        size_t cfbEnd = checkedAdd( cfbOffset, cfbBytes, lengthOffset, "OLE item CFB extends past footer" );
        requireBytes( cfbOffset, CFB_MAGIC, std::size( CFB_MAGIC ), "invalid embedded OLE CFB magic" );
        requireBytes( cfbOffset + 8, CFB_ZERO_CLSID, std::size( CFB_ZERO_CLSID ),
                      "invalid embedded OLE CFB reserved class ID" );
        requireBytes( cfbOffset + 28, CFB_BYTE_ORDER, std::size( CFB_BYTE_ORDER ),
                      "invalid embedded OLE CFB byte order" );
        requireBytes( cfbOffset + 34, CFB_ZERO_PADDING, std::size( CFB_ZERO_PADDING ),
                      "invalid embedded OLE CFB header padding" );
        size_t trailer = item + 1 == containerItemCount ? FINAL_OLE_TRAILER_SIZE : BETWEEN_OLE_TRAILER_SIZE;
        size_t itemEnd = checkedAdd( cfbEnd, trailer, cfbEnd, "OLE item trailer extends past footer" );
        requireBytes( cfbEnd, FOOTER_GUID, FOOTER_GUID_SIZE, "invalid embedded OLE trailer class ID" );

        SCH_SDB_BLOCK cfbBlock{
            SCH_SDB_BLOCK_KIND::CFB_CONTAINER_ITEM, static_cast<int>( item ), cfbOffset, cfbBytes, 1, 0
        };
        m_blocks.push_back( cfbBlock );
        m_blocks.push_back( { SCH_SDB_BLOCK_KIND::FOOTER_AUX, -1, cfbEnd, trailer, 1, 0 } );

        constexpr size_t extentOffsetInTrailer = FOOTER_GUID_SIZE;
        constexpr size_t boxOffsetInTrailer = extentOffsetInTrailer + 16;
        constexpr size_t sheetPlaneOffsetInTrailer = boxOffsetInTrailer + 16;
        constexpr size_t flagsOffsetInTrailer = sheetPlaneOffsetInTrailer + 4;
        size_t           extentOffset = cfbEnd + extentOffsetInTrailer;
        size_t           boxOffset = cfbEnd + boxOffsetInTrailer;
        SCH_SDB_OLE_ITEM oleItem;
        oleItem.cfb = cfbBlock;
        oleItem.extent = { m_cursor.I32At( extentOffset ), m_cursor.I32At( extentOffset + 4 ),
                           m_cursor.I32At( extentOffset + 8 ), m_cursor.I32At( extentOffset + 12 ) };
        oleItem.left = m_cursor.I32At( boxOffset );
        oleItem.bottom = m_cursor.I32At( boxOffset + 4 );
        oleItem.right = m_cursor.I32At( boxOffset + 8 );
        oleItem.top = m_cursor.I32At( boxOffset + 12 );
        oleItem.sheetPlane = m_cursor.U32At( cfbEnd + sheetPlaneOffsetInTrailer );
        oleItem.flags = m_cursor.U32At( cfbEnd + flagsOffsetInTrailer );

        if( oleItem.sheetPlane >= sheetCount )
            throwAt( cfbEnd + sheetPlaneOffsetInTrailer, "embedded OLE item sheet index is out of range" );

        oleItem.trailerOffset = cfbEnd;
        oleItem.extentOffset = extentOffset;
        oleItem.boxOffset = boxOffset;
        m_oleItems.push_back( oleItem );

        if( item + 1 < containerItemCount )
            lengthOffset = itemEnd - 4;

        offset = itemEnd;
    }

    if( offset != m_footerOffset )
        throwAt( offset, "embedded OLE items do not end at schematic footer" );
}


void PADS_SCH_SDB::throwAt( size_t aOffset, const wxString& aDetail ) const
{
    THROW_IO_ERROR(
            wxString::Format( "PADS Logic binary v0x%04X at offset 0x%zX: %s", m_version, aOffset, aDetail.c_str() ) );
}

} // namespace PADS_SCH_BINARY
