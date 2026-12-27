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

#ifndef REFERENCED_LIBRARIES_FIXTURE_H
#define REFERENCED_LIBRARIES_FIXTURE_H

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <wx/string.h>

#include <qa_utils/wx_utils/unit_test_utils.h>


/**
 * A project folder with symbol libraries and database libraries over the QA database, whose rows take their symbols
 * from the libraries Device, Connector and 4xxx.
 */
class REFERENCED_LIBRARIES_FIXTURE
{
public:
    REFERENCED_LIBRARIES_FIXTURE()
    {
        m_dir = std::filesystem::temp_directory_path()
                / wxString::Format( wxS( "kicad_qa_reflibs_%p" ), (void*) this ).ToStdString();
        std::filesystem::remove_all( m_dir );
        std::filesystem::create_directories( m_dir );
        std::filesystem::copy_file( KI_TEST::GetTestDataRootDir() + "dblib/database.sqlite",
                                    m_dir / "database.sqlite" );
    }

    ~REFERENCED_LIBRARIES_FIXTURE()
    {
        std::error_code ec;
        std::filesystem::remove_all( m_dir, ec );
    }

    wxString Path() const { return wxString( m_dir.string() ); }

    /// A library of two-pin symbols
    void AddSymbols( const std::string& aNickname, const std::vector<std::string>& aNames )
    {
        std::ofstream file( m_dir / ( aNickname + ".kicad_sym" ) );
        file << "(kicad_symbol_lib (version 20241209) (generator \"qa\") (generator_version \"9.0\")\n";

        for( const std::string& name : aNames )
        {
            file << "(symbol \"" << name << "\" (exclude_from_sim no) (in_bom yes) (on_board yes)\n"
                 << "(property \"Reference\" \"U\" (at 0 0 0)) (property \"Value\" \"" << name << "\" (at 0 0 0))\n"
                 << "(symbol \"" << name << "_1_1\"\n";

            for( const char* pin : { "1", "2" } )
            {
                file << "(pin passive line (at 0 " << pin << " 0) (length 1.27) (name \"~\") (number \"" << pin
                     << "\"))\n";
            }

            file << "))\n";
        }

        file << ")\n";
        m_rows.push_back( { aNickname, "KiCad", aNickname + ".kicad_sym" } );
    }

    /// A database library listing the Resistors table under "Resistors/"
    void AddDatabase( const std::string& aNickname )
    {
        std::ofstream file( m_dir / ( aNickname + ".kicad_dbl" ) );
        file << R"({ "meta": { "version": 1 }, "name": "QA", "cache": { "max_age": 600, "max_size": 256 },
  "source": { "type": "sqlite", "path": "${CWD}/database.sqlite", "timeout_seconds": 5 },
  "libraries": [ { "name": "Resistors", "table": "Resistors", "key": "Part ID", "symbols": "Symbols",
                   "footprints": "Footprints", "fields": [] } ] })";
        m_rows.push_back( { aNickname, "Database", aNickname + ".kicad_dbl" } );
    }

    /// Writes the project's table with the libraries in the order they were added
    void WriteTable() const
    {
        std::ofstream file( m_dir / "sym-lib-table" );
        file << "(sym_lib_table\n  (version 7)\n";

        for( const ROW& row : m_rows )
        {
            file << "  (lib (name \"" << row.nickname << "\")(type \"" << row.type << "\")(uri \""
                 << ( m_dir / row.file ).generic_string() << "\")(options \"\")(descr \"\"))\n";
        }

        file << ")\n";
    }

private:
    struct ROW
    {
        std::string nickname;
        std::string type;
        std::string file;
    };

    std::filesystem::path m_dir;
    std::vector<ROW>      m_rows;
};

#endif // REFERENCED_LIBRARIES_FIXTURE_H
