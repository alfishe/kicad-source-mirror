/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef ORCAD_DSN_BUILDER_H_
#define ORCAD_DSN_BUILDER_H_

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <utility>
#include <vector>

/** Builds small OrCAD Capture designs in the pre-2003 framing, to test the importer on whole files. */
namespace ORCAD_DSN
{

struct BYTES
{
    std::vector<char> data;

    BYTES& U8( uint32_t aValue )
    {
        data.push_back( static_cast<char>( aValue ) );
        return *this;
    }

    BYTES& U16( uint32_t aValue ) { return U8( aValue & 0xFF ).U8( ( aValue >> 8 ) & 0xFF ); }
    BYTES& U32( uint32_t aValue ) { return U16( aValue & 0xFFFF ).U16( aValue >> 16 ); }

    BYTES& Zeros( size_t aCount )
    {
        data.insert( data.end(), aCount, 0 );
        return *this;
    }

    BYTES& Lzt( const std::string& aText )
    {
        U16( static_cast<uint32_t>( aText.size() ) );
        data.insert( data.end(), aText.begin(), aText.end() );
        return U8( 0 );
    }

    /** Record type and an empty property list. */
    BYTES& Header( int aType ) { return U8( aType ).U16( 0 ); }
};


struct WIRE
{
    uint32_t                         id;
    uint32_t                         net;
    std::vector<std::pair<int, int>> points; ///< versions 1 and 2 use the first and the last
    std::string                      alias;
    bool                             bus = false;
};


struct PIN
{
    int      x;
    int      y;
    uint32_t wire = 0;
    uint32_t net = 0; ///< for a pin that touches no wire
};


struct PART
{
    std::string      reference;
    std::string      package;
    std::vector<PIN> pins;
};


/** Positions on the page; the block itself covers x 1000 + 300 * index to + 200, y 500 to 600. */
struct BLOCK_PIN
{
    std::string name;
    int         x;
    int         y;
    uint32_t    wire = 0;
};


struct BLOCK
{
    std::string            folder;
    uint32_t               id = 0; ///< for the occurrence tree
    std::vector<BLOCK_PIN> pins;
};


/** A power symbol, an off-page connector or a port. */
struct CONNECTOR
{
    std::string name;
    int         x;
    int         y;
};


struct BUS
{
    uint32_t              net;
    std::vector<uint32_t> members;
};


struct PAGE
{
    std::vector<std::pair<std::string, uint32_t>> nets;
    std::vector<BUS>                              buses;
    std::vector<WIRE>                             wires;
    std::vector<PART>                             parts;
    std::vector<BLOCK>                            blocks;
    std::vector<CONNECTOR>                        ports;
    std::vector<CONNECTOR>                        powers;
    std::vector<CONNECTOR>                        offpage;
    std::vector<WIRE>                             busEntries; ///< only the points count
};


struct SYMBOL_PIN
{
    std::string name;
    std::string number;
    int         x;
    int         y;
    bool        hiddenPower = false;
};


class DESIGN
{
public:
    explicit DESIGN( int aMajor ) :
            m_major( aMajor )
    {
    }

    void AddPage( const std::string& aFolder, const std::string& aName, const PAGE& aPage )
    {
        m_folders[aFolder].push_back( aName );
        m_streams["Views/" + aFolder + "/Pages/" + aName] = page( aName, aPage );
    }

    /** Net names of the occurrence tree, and of its child blocks by block id and folder. Without a call the
     *  design stores no tree. */
    void SetOccurrenceNets( const std::vector<std::string>& aNames, const std::vector<BLOCK>& aBlocks = {},
                            const std::vector<std::string>& aChildNames = {} )
    {
        BYTES    out;
        uint32_t id = 0;

        auto nets = [&]( const std::vector<std::string>& aNets )
        {
            out.U16( static_cast<uint32_t>( aNets.size() ) );

            for( const std::string& name : aNets )
                out.Header( 0x43 ).U32( ++id ).Lzt( name );

            out.U16( 0 );
        };

        out.Lzt( "TOP" ).Zeros( 5 ).U16( 0 );
        nets( aNames );
        out.U16( static_cast<uint32_t>( aBlocks.size() ) );

        for( const BLOCK& block : aBlocks )
        {
            out.Header( 0x42 ).U32( ++id ).U32( block.id ).Lzt( block.folder ).Lzt( "" ).U16( 0xFFFF );

            // A version 1 pin occurrence with a negative id holds a name, not an index
            out.U16( m_major < 2 ? static_cast<uint32_t>( block.pins.size() ) : 0 );

            for( size_t i = 0; m_major < 2 && i < block.pins.size(); ++i )
                out.Header( 0x44 ).U32( 0xFFFFFF00 + static_cast<uint32_t>( i ) ).Lzt( block.pins[i].name );

            nets( aChildNames );
            out.U16( 0 );
        }

        m_streams[m_major < 2 ? "Hierarchy" : "Views/TOP/Hierarchy/Hierarchy"] = out.data;
    }

    /** A cached symbol and its package. The symbol displays one property. */
    void AddPackage( const std::string& aName, const std::vector<SYMBOL_PIN>& aPins )
    {
        BYTES& symbol = m_cacheSymbols;
        symbol.Lzt( aName + ".Normal" ).U16( 1 ).Lzt( "" ).U32( 0 ).U32( 0 ).U8( 24 ).U8( 0 );
        symbol.Header( 24 ).Lzt( aName + ".Normal" ).Lzt( "" ).U32( 0x30 ).U16( 0 );
        symbol.U16( 0 ).U16( 0 ).U16( 100 ).U16( 100 );
        symbol.U16( static_cast<uint32_t>( aPins.size() ) );

        for( const SYMBOL_PIN& pin : aPins )
        {
            int length = pin.hiddenPower ? 0 : 10;
            symbol.Header( 26 ).Lzt( pin.name );
            symbol.U32( pin.x + length ).U32( pin.y ).U32( pin.x ).U32( pin.y );
            symbol.U16( pin.hiddenPower ? 0x81 : 0x20 ).U16( 0 ).U32( pin.hiddenPower ? 7 : 4 );
            symbol.U8( 26 ).Zeros( 3 ).U16( 0 );
        }

        symbol.U16( 1 );
        displayProperty( symbol, "Value" );
        symbol.Lzt( "" ).Lzt( "" ).Lzt( "U" ).Lzt( "" ).U16( 0 );
        ++m_symbolCount;

        BYTES& package = m_cachePackages;
        package.Lzt( aName ).U16( 1 ).Lzt( "" ).U32( 0 ).U32( 0 ).U8( 31 ).U8( 0 );
        package.Header( 31 ).Lzt( aName ).Lzt( "" ).Lzt( "U" ).Lzt( "" ).Lzt( "" );
        package.U16( 1 ).Header( 32 ).Lzt( "" ).Lzt( "" ).U16( static_cast<uint32_t>( aPins.size() ) );

        for( const SYMBOL_PIN& pin : aPins )
            package.Lzt( pin.number ).U8( 0 );
    }

    void Save( const std::filesystem::path& aPath )
    {
        for( const auto& [folder, pages] : m_folders )
        {
            BYTES out;
            out.Header( 9 ).Lzt( folder ).U32( 0 ).U16( static_cast<uint32_t>( pages.size() ) );

            // Stored last page first
            for( auto name = pages.rbegin(); name != pages.rend(); ++name )
                out.Lzt( *name );

            m_streams["Views/" + folder + "/Schematic"] = out.data;
        }

        BYTES cache;
        cache.U16( 0 ).U16( 3 );
        connectorSymbol( cache, "POWER", 33 );
        connectorSymbol( cache, "OFFPAGE", 35 );
        connectorSymbol( cache, "PORT", 34 );
        cache.U16( m_symbolCount );
        cache.data.insert( cache.data.end(), m_cacheSymbols.data.begin(), m_cacheSymbols.data.end() );
        cache.U16( 0 ).U16( m_symbolCount );
        cache.data.insert( cache.data.end(), m_cachePackages.data.begin(), m_cachePackages.data.end() );
        m_streams["Cache"] = cache.data;
        m_streams["Library"] = library();

        writeCompoundFile( aPath );
    }

private:
    uint32_t stringIndex( const std::string& aText )
    {
        auto it = std::find( m_strings.begin(), m_strings.end(), aText );

        if( it == m_strings.end() )
            it = m_strings.insert( m_strings.end(), aText );

        return static_cast<uint32_t>( it - m_strings.begin() );
    }

    void displayProperty( BYTES& aOut, const std::string& aName )
    {
        aOut.Header( 39 ).U16( stringIndex( aName ) ).U16( 0 ).U16( 0 ).U16( 0 );

        // Versions 0 and 1 end with the color and an uninitialized byte
        if( m_major < 2 )
            aOut.U8( 0x30 ).U8( 0x97 );
        else
            aOut.U8( 0x30 ).U16( 0x100 ).U8( 0 );
    }

    /** A 20 x 10 connector symbol with its pin at (10, 10). */
    static void connectorSymbol( BYTES& aOut, const std::string& aName, int aType )
    {
        aOut.Lzt( aName ).U16( 1 ).Lzt( "" ).U32( 0 ).U32( 0 ).U8( aType ).U8( 0 );
        aOut.Header( aType ).Lzt( aName ).Lzt( "" ).U32( 0x30 ).U16( 0 );
        aOut.U16( 0 ).U16( 0 ).U16( 20 ).U16( 10 ).U16( 1 );
        aOut.Header( 26 ).Lzt( "$PIN0" ).U32( 10 ).U32( 10 ).U32( 10 ).U32( 10 );
        aOut.U16( 0x21 ).U16( 0 ).U32( 2 ).U8( 26 ).Zeros( 3 ).U16( 0 ).U16( 0 );
    }

    static void pageSettings( BYTES& aOut )
    {
        aOut.Zeros( 24 ).U32( 17000 ).U32( 11000 ).U32( 100 ).Zeros( 120 );
    }

    std::vector<char> library() const
    {
        BYTES out;
        out.data.resize( 32 );
        std::strcpy( out.data.data(), "OrCAD Windows Design" );
        out.U16( m_major ).U16( 0 ).Zeros( 12 ).U16( 1 );

        if( m_major >= 2 )
            out.U16( 17 );

        out.Zeros( 17 * 2 + 8 );

        for( int i = 0; i < 8; ++i )
            out.Lzt( "" );

        pageSettings( out );
        out.U16( static_cast<uint32_t>( m_strings.size() ) );

        for( const std::string& text : m_strings )
            out.Lzt( text );

        return out.U16( 0 ).Zeros( 8 ).Lzt( "TOP" ).data;
    }

    void wire( BYTES& aOut, const WIRE& aWire )
    {
        aOut.Header( aWire.bus ? 21 : 20 ).U32( aWire.id ).U32( aWire.net ).U32( 0x30 );

        if( m_major < 1 )
        {
            aOut.U16( static_cast<uint32_t>( aWire.points.size() ) );

            for( const auto& [x, y] : aWire.points )
                aOut.U32( x ).U32( y );
        }
        else
        {
            aOut.U32( aWire.points.front().first ).U32( aWire.points.front().second );
            aOut.U32( aWire.points.back().first ).U32( aWire.points.back().second ).U8( 0 );
        }

        aOut.U16( aWire.alias.empty() ? 0 : 1 );

        if( !aWire.alias.empty() )
        {
            aOut.Header( 49 ).U32( aWire.points.back().first ).U32( aWire.points.back().second );
            aOut.U32( 0x30 ).U32( 0 ).U32( 0 ).Lzt( aWire.alias );
        }

        aOut.U16( 0 );
    }

    void connectors( BYTES& aOut, int aType, const std::vector<CONNECTOR>& aConnectors )
    {
        aOut.U16( static_cast<uint32_t>( aConnectors.size() ) );

        for( const CONNECTOR& connector : aConnectors )
        {
            aOut.Header( aType ).U16( stringIndex( connector.name ) ).U16( 0xFFFF ).Zeros( 4 );
            aOut.Lzt( aType == 37 ? "POWER" : aType == 38 ? "OFFPAGE" : "PORT" ).U32( ++m_objectId );
            aOut.U16( 0 ).U16( 0 ).U16( 10 ).U16( 20 ).U16( connector.x - 10 ).U16( connector.y - 10 );
            aOut.U8( 0x30 ).U8( 0 ).Zeros( 2 ).U16( 0 ).U8( 0 ).Zeros( aType == 23 ? 9 : 5 );
        }
    }

    void part( BYTES& aOut, const PART& aPart )
    {
        int x = aPart.pins.front().x;
        int y = aPart.pins.front().y;

        aOut.Header( 13 ).U16( 0xFFFF ).U16( 0xFFFF ).Zeros( 4 ).Lzt( aPart.package + ".Normal" );
        aOut.U32( ++m_objectId ).U16( y ).U16( x ).U16( y + 100 ).U16( x + 100 ).U16( x ).U16( y );
        aOut.U8( 0x30 ).U8( 0 ).Zeros( 2 ).U16( 0 ).U8( 0 ).Lzt( aPart.reference );
        aOut.U16( stringIndex( aPart.package ) ).Zeros( 6 ).U16( static_cast<uint32_t>( aPart.pins.size() ) );

        for( size_t i = 0; i < aPart.pins.size(); ++i )
        {
            const PIN& pin = aPart.pins[i];
            aOut.Header( 16 ).U16( static_cast<uint32_t>( i + 1 ) ).U16( pin.x ).U16( pin.y );
            aOut.U32( pin.wire ).U32( pin.net ).U16( 0 );
        }

        aOut.Lzt( aPart.package ).U16( 0 );
    }

    void block( BYTES& aOut, const BLOCK& aBlock, int aIndex )
    {
        int x = 1000 + 300 * aIndex;
        int y = 500;

        auto isBus = []( const BLOCK_PIN& aPin )
        {
            return aPin.name.find( '[' ) != std::string::npos;
        };

        aOut.Header( 12 ).U16( stringIndex( aBlock.folder ) ).U16( 0xFFFF ).Zeros( 4 ).Lzt( "" );
        aOut.U32( aBlock.id ? aBlock.id : ++m_objectId );
        aOut.U16( y ).U16( x ).U16( y + 100 ).U16( x + 200 ).U16( x ).U16( y );
        aOut.U8( 0x30 ).U8( 0 ).Zeros( 2 ).U16( 0 ).U8( 24 );
        aOut.Header( 24 ).Lzt( "" ).Lzt( "" ).U32( 0x30 ).U16( 0 ).U16( 0 ).U16( 0 ).U16( 200 ).U16( 100 );
        aOut.U16( static_cast<uint32_t>( aBlock.pins.size() ) );

        for( const BLOCK_PIN& pin : aBlock.pins )
        {
            int type = isBus( pin ) ? 27 : 26;
            aOut.Header( type ).Lzt( pin.name ).U32( pin.x - x ).U32( pin.y - y ).U32( pin.x - x ).U32( pin.y - y );
            aOut.U16( 0x79 ).U16( 0 ).U32( 0 ).U8( type ).Zeros( 3 ).U16( 0 );
        }

        aOut.U16( 0 ).Lzt( "" ).Lzt( "" ).Lzt( "" ).Lzt( "" ).U16( 0 );
        aOut.Lzt( "BLOCK" + std::to_string( aIndex ) ).U16( 0xFFFF ).U16( 0xFFFF );
        aOut.U16( stringIndex( aBlock.folder ) ).U16( 0xFFFF ).U16( static_cast<uint32_t>( aBlock.pins.size() ) );

        for( size_t i = 0; i < aBlock.pins.size(); ++i )
        {
            const BLOCK_PIN& pin = aBlock.pins[i];
            aOut.Header( isBus( pin ) ? 17 : 16 ).U16( static_cast<uint32_t>( i + 1 ) ).U16( pin.x ).U16( pin.y );
            aOut.U32( pin.wire ).U32( 0 ).U16( 0 );
        }
    }

    std::vector<char> page( const std::string& aName, const PAGE& aPage )
    {
        BYTES out;
        out.Header( 10 ).Lzt( aName ).Lzt( "C" );
        pageSettings( out );
        out.U16( 0 ).U16( 0 ).U16( static_cast<uint32_t>( aPage.buses.size() ) );

        for( const BUS& bus : aPage.buses )
        {
            out.U32( bus.net ).Lzt( "" ).U16( static_cast<uint32_t>( bus.members.size() ) );

            for( uint32_t member : bus.members )
                out.U32( member );
        }

        out.U16( static_cast<uint32_t>( aPage.nets.size() ) );

        for( const auto& [name, id] : aPage.nets )
            out.Lzt( name ).U32( id );

        out.U16( static_cast<uint32_t>( aPage.wires.size() ) );

        for( const WIRE& item : aPage.wires )
            wire( out, item );

        out.U16( static_cast<uint32_t>( aPage.parts.size() + aPage.blocks.size() ) );

        for( const PART& item : aPage.parts )
            part( out, item );

        for( size_t i = 0; i < aPage.blocks.size(); ++i )
            block( out, aPage.blocks[i], static_cast<int>( i ) );

        connectors( out, 23, aPage.ports );
        connectors( out, 37, aPage.powers );
        connectors( out, 38, aPage.offpage );
        out.U16( 0 ).U16( static_cast<uint32_t>( aPage.busEntries.size() ) );

        for( const WIRE& entry : aPage.busEntries )
        {
            out.Header( 29 ).U32( 0x30 );
            out.U32( entry.points.front().first ).U32( entry.points.front().second );
            out.U32( entry.points.back().first ).U32( entry.points.back().second ).Zeros( 8 );
        }

        return out.U16( 0 ).data;
    }

    /** A version 3 compound file. Its zero mini stream cutoff keeps every stream in whole sectors. */
    void writeCompoundFile( const std::filesystem::path& aPath ) const
    {
        constexpr uint32_t NONE = 0xFFFFFFFF;
        constexpr uint32_t END = 0xFFFFFFFE;
        constexpr uint32_t FAT = 0xFFFFFFFD;
        constexpr size_t   SECTOR = 512;

        struct ENTRY
        {
            std::string name;
            int         type;
            uint32_t    sibling = 0xFFFFFFFF;
            uint32_t    child = 0xFFFFFFFF;
            uint32_t    start = 0xFFFFFFFE;
            uint32_t    size = 0;
        };

        std::vector<ENTRY>              entries = { { "Root Entry", 5 } };
        std::map<std::string, uint32_t> storages = { { "", 0 } };
        std::vector<char>               sectors;
        std::vector<uint32_t>           fat;

        auto append = [&]( const std::vector<char>& aData )
        {
            uint32_t start = static_cast<uint32_t>( fat.size() );

            sectors.insert( sectors.end(), aData.begin(), aData.end() );
            sectors.resize( ( sectors.size() + SECTOR - 1 ) / SECTOR * SECTOR );

            while( fat.size() < sectors.size() / SECTOR )
                fat.push_back( static_cast<uint32_t>( fat.size() + 1 ) );

            fat.back() = END;
            return start;
        };

        auto link = [&]( const std::string& aPath, int aType )
        {
            size_t      slash = aPath.rfind( '/' );
            uint32_t    parent = storages.at( slash == std::string::npos ? "" : aPath.substr( 0, slash ) );
            uint32_t    index = static_cast<uint32_t>( entries.size() );
            std::string name = slash == std::string::npos ? aPath : aPath.substr( slash + 1 );

            entries.push_back( { name, aType, entries[parent].child } );
            entries[parent].child = index;
            return index;
        };

        for( const auto& [path, data] : m_streams )
        {
            for( size_t slash = path.find( '/' ); slash != std::string::npos; slash = path.find( '/', slash + 1 ) )
            {
                std::string storage = path.substr( 0, slash );

                if( !storages.count( storage ) )
                    storages[storage] = link( storage, 1 );
            }

            uint32_t index = link( path, 2 );
            entries[index].start = append( data );
            entries[index].size = static_cast<uint32_t>( data.size() );
        }

        BYTES directory;

        for( const ENTRY& entry : entries )
        {
            BYTES out;

            for( char c : entry.name )
                out.U16( static_cast<unsigned char>( c ) );

            out.data.resize( 64 );
            out.U16( static_cast<uint32_t>( 2 * entry.name.size() + 2 ) ).U8( entry.type ).U8( 1 );
            out.U32( NONE ).U32( entry.sibling ).U32( entry.child ).Zeros( 36 );
            out.U32( entry.start ).U32( entry.size ).U32( 0 );
            directory.data.insert( directory.data.end(), out.data.begin(), out.data.end() );
        }

        uint32_t directoryStart = append( directory.data );
        size_t   fatSectors = 1;

        while( ( fat.size() + fatSectors ) * 4 > fatSectors * SECTOR )
            ++fatSectors;

        uint32_t fatStart = static_cast<uint32_t>( fat.size() );
        fat.insert( fat.end(), fatSectors, FAT );
        fat.resize( fatSectors * SECTOR / 4, NONE );

        BYTES header;
        header.U32( 0xE011CFD0 ).U32( 0xE11AB1A1 ).Zeros( 16 ).U16( 0x3E ).U16( 3 ).U16( 0xFFFE ).U16( 9 ).U16( 6 );
        header.Zeros( 6 ).U32( 0 ).U32( static_cast<uint32_t>( fatSectors ) ).U32( directoryStart ).U32( 0 );
        header.U32( 0 ).U32( END ).U32( 0 ).U32( END ).U32( 0 );

        for( uint32_t i = 0; i < 109; ++i )
            header.U32( i < fatSectors ? fatStart + i : NONE );

        for( uint32_t next : fat )
        {
            BYTES word;
            word.U32( next );
            sectors.insert( sectors.end(), word.data.begin(), word.data.end() );
        }

        std::ofstream file( aPath, std::ios::binary );
        file.write( header.data.data(), static_cast<std::streamsize>( header.data.size() ) );
        file.write( sectors.data(), static_cast<std::streamsize>( sectors.size() ) );
    }

    int                                             m_major;
    uint32_t                                        m_objectId = 100000;
    uint32_t                                        m_symbolCount = 0;
    BYTES                                           m_cacheSymbols;
    BYTES                                           m_cachePackages;
    std::vector<std::string>                        m_strings;
    std::map<std::string, std::vector<std::string>> m_folders;
    std::map<std::string, std::vector<char>>        m_streams;
};

} // namespace ORCAD_DSN

#endif // ORCAD_DSN_BUILDER_H_
