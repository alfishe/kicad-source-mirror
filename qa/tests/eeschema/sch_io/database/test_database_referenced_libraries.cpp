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

#include <memory>

#include <lib_symbol.h>
#include <libraries/library_manager.h>
#include <libraries/symbol_library_adapter.h>

#include "referenced_libraries_fixture.h"


namespace
{

std::unique_ptr<LIB_SYMBOL> loadPart( SYMBOL_LIBRARY_ADAPTER& aAdapter, const wxString& aNickname,
                                      const wxString& aPart )
{
    return std::unique_ptr<LIB_SYMBOL>( aAdapter.LoadSymbol( aNickname, wxS( "Resistors/" ) + aPart ) );
}


size_t pinCount( const std::unique_ptr<LIB_SYMBOL>& aSymbol )
{
    return aSymbol ? aSymbol->GetGraphicalPins().size() : 0;
}


/// aFiller more symbols make Device slow to read
void addSymbolLibraries( REFERENCED_LIBRARIES_FIXTURE& aLibs, int aFiller = 0 )
{
    std::vector<std::string> device = { "R", "R_US", "C" };

    for( int i = 0; i < aFiller; ++i )
        device.push_back( "Filler" + std::to_string( i ) );

    aLibs.AddSymbols( "Device", device );
    aLibs.AddSymbols( "Connector", { "Barrel_Jack" } );
    aLibs.AddSymbols( "4xxx", { "4001" } );
}

} // namespace


BOOST_AUTO_TEST_SUITE( DatabaseReferencedLibraries )


BOOST_AUTO_TEST_CASE( LoadedAloneReadsItsSymbolLibraries )
{
    REFERENCED_LIBRARIES_FIXTURE libs;
    libs.AddDatabase( "Parts" );
    addSymbolLibraries( libs );
    libs.WriteTable();

    LIBRARY_MANAGER manager;
    manager.LoadProjectTables( libs.Path(), { LIBRARY_TABLE_TYPE::SYMBOL } );
    SYMBOL_LIBRARY_ADAPTER adapter( manager );

    adapter.LoadLibraryEntry( wxS( "Parts" ) );
    BOOST_REQUIRE( adapter.IsLibraryLoaded( wxS( "Parts" ) ) );

    BOOST_CHECK_EQUAL( pinCount( loadPart( adapter, wxS( "Parts" ), wxS( "RES-002" ) ) ), 2u );

    // One body style for each of the row's four symbols, which come from three libraries
    std::unique_ptr<LIB_SYMBOL> composite = loadPart( adapter, wxS( "Parts" ), wxS( "RES-001" ) );
    BOOST_REQUIRE( composite );
    BOOST_CHECK_EQUAL( composite->GetBodyStyleCount(), 4 );
    BOOST_CHECK_EQUAL( composite->GetGraphicalPins().size(), 8u );
}


BOOST_AUTO_TEST_CASE( BackgroundLoadKeepsEverySymbol )
{
    // Device is still being read when the database's rows are there
    REFERENCED_LIBRARIES_FIXTURE libs;
    libs.AddDatabase( "Parts" );
    addSymbolLibraries( libs, 10000 );
    libs.WriteTable();

    for( int run = 0; run < 3; ++run )
    {
        LIBRARY_MANAGER manager;
        manager.LoadProjectTables( libs.Path(), { LIBRARY_TABLE_TYPE::SYMBOL } );
        SYMBOL_LIBRARY_ADAPTER adapter( manager );

        adapter.AsyncLoad();
        adapter.BlockUntilLoaded();

        BOOST_CHECK_EQUAL( adapter.AsyncLoadProgress().value_or( 0.0f ), 1.0f );

        size_t empty = 0;

        for( const wxString& name : adapter.GetSymbolNames( wxS( "Parts" ) ) )
        {
            std::unique_ptr<LIB_SYMBOL> symbol( adapter.LoadSymbol( wxS( "Parts" ), name ) );
            empty += pinCount( symbol ) == 0;
        }

        BOOST_CHECK_EQUAL( empty, 0u );
        BOOST_CHECK_EQUAL( pinCount( loadPart( adapter, wxS( "Parts" ), wxS( "RES-001" ) ) ), 8u );
    }
}


/// Device and Connector are database libraries here, and the rows of each refer to both
BOOST_AUTO_TEST_CASE( LibrariesReferringToEachOtherLoad )
{
    REFERENCED_LIBRARIES_FIXTURE libs;
    libs.AddDatabase( "Device" );
    libs.AddDatabase( "Connector" );
    libs.AddSymbols( "4xxx", { "4001" } );
    libs.WriteTable();

    for( int run = 0; run < 25; ++run )
    {
        LIBRARY_MANAGER manager;
        manager.LoadProjectTables( libs.Path(), { LIBRARY_TABLE_TYPE::SYMBOL } );
        SYMBOL_LIBRARY_ADAPTER adapter( manager );

        adapter.AsyncLoad();
        adapter.BlockUntilLoaded();

        for( const wxString& nickname : { wxS( "Device" ), wxS( "Connector" ) } )
        {
            BOOST_CHECK( adapter.IsLibraryLoaded( nickname ) );
            BOOST_CHECK_EQUAL( pinCount( loadPart( adapter, nickname, wxS( "RES-001" ) ) ), 2u );
        }
    }
}


BOOST_AUTO_TEST_SUITE_END()
