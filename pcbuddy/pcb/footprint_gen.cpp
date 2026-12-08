/*
 * This program source code file is part of PCBuddy, a fork of KiCad.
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
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <pcbuddy/pcb/footprint_gen.h>

#include <board.h>
#include <footprint.h>
#include <footprint_library_adapter.h>
#include <ki_exception.h>
#include <libraries/library_manager.h>
#include <libraries/library_table.h>
#include <pad.h>
#include <pcb_field.h>
#include <pcb_shape.h>
#include <pcb_io/pcb_io.h>
#include <pcb_io/pcb_io_mgr.h>
#include <pgm_base.h>
#include <project_pcb.h>

#include <pcbuddy/agent/tool_registry.h>

#include <wx/ffile.h>
#include <wx/filename.h>

#include <algorithm>
#include <cmath>
#include <optional>

using json = nlohmann::json;
namespace fs = std::filesystem;


namespace
{

int iu( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


double mm( const json& aArgs, const char* aKey )
{
    double v = aArgs.at( aKey ).get<double>();

    if( !( v > 0 ) || v > 500 )
        throw TOOL_ERROR( std::string( "create_footprint: " ) + aKey + " must be above 0 and at most 500 mm" );

    return v;
}


/// What a pad is made of, shared by a pattern's pads.
struct PAD_KIND
{
    bool      tht = false;
    bool      npth = false;
    double    drill = 0;
    PAD_SHAPE shape = PAD_SHAPE::ROUNDRECT;
};


PAD* addPad( FOOTPRINT& aFp, const wxString& aNumber, double aX, double aY, double aW, double aH,
             const PAD_KIND& aKind, double aRotation = 0 )
{
    PAD* pad = new PAD( &aFp );

    aFp.Add( pad, ADD_MODE::APPEND ); // keep pads in the order given
    pad->SetNumber( aKind.npth ? wxString() : aNumber );
    pad->SetPosition( VECTOR2I( iu( aX ), iu( aY ) ) );
    pad->SetPadstackMode( PADSTACK::MODE::NORMAL );
    pad->SetShape( PADSTACK::ALL_LAYERS, aKind.shape );
    pad->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( iu( aW ), iu( aH ) ) );

    if( aKind.shape == PAD_SHAPE::ROUNDRECT )
        pad->SetRoundRectRadiusRatio( PADSTACK::ALL_LAYERS, 0.25 );

    if( aKind.npth )
    {
        pad->SetAttribute( PAD_ATTRIB::NPTH );
        pad->SetLayerSet( PAD::UnplatedHoleMask() );
    }
    else if( aKind.tht )
    {
        pad->SetAttribute( PAD_ATTRIB::PTH );
        pad->SetLayerSet( PAD::PTHMask() );
    }
    else
    {
        pad->SetAttribute( PAD_ATTRIB::SMD );
        pad->SetLayerSet( PAD::SMDMask() );
    }

    if( aKind.tht || aKind.npth )
    {
        if( !( aKind.drill > 0 ) || ( !aKind.npth && aKind.drill >= std::min( aW, aH ) ) )
            throw TOOL_ERROR( "create_footprint: pad " + aNumber.ToStdString()
                              + " needs drill_mm above 0 and smaller than the pad" );

        pad->SetDrillSize( VECTOR2I( iu( aKind.drill ), iu( aKind.drill ) ) );
    }

    if( aRotation != 0 )
        pad->SetOrientationDegrees( aRotation );

    return pad;
}


PAD_SHAPE shapeArg( const std::string& aShape )
{
    if( aShape == "rect" )
        return PAD_SHAPE::RECTANGLE;
    if( aShape == "roundrect" )
        return PAD_SHAPE::ROUNDRECT;
    if( aShape == "circle" )
        return PAD_SHAPE::CIRCLE;
    if( aShape == "oval" )
        return PAD_SHAPE::OVAL;

    throw TOOL_ERROR( "create_footprint: shape must be rect, roundrect, circle or oval" );
}


/// Pads of a dual (SOIC, SOP, DFN, DIP) or quad (QFP, QFN) row pattern, numbered counter-clockwise from the
/// top of the left row.
void addPattern( FOOTPRINT& aFp, const json& aPattern )
{
    std::string kind = aPattern.at( "kind" ).get<std::string>();
    int         pins = aPattern.at( "pins" ).get<int>();
    double      pitch = mm( aPattern, "pitch_mm" );
    double      sx = mm( aPattern, "span_mm" );
    double      sy = aPattern.contains( "span_y_mm" ) ? mm( aPattern, "span_y_mm" ) : sx;
    double      l = mm( aPattern, "pad_l_mm" ); // across the row
    double      w = mm( aPattern, "pad_w_mm" ); // along the row
    PAD_KIND    pad;

    pad.tht = aPattern.value( "type", "smd" ) == "tht";
    pad.drill = aPattern.value( "drill_mm", 0.0 );
    pad.shape = pad.tht ? ( l == w ? PAD_SHAPE::CIRCLE : PAD_SHAPE::OVAL ) : PAD_SHAPE::ROUNDRECT;

    int sides = kind == "dual" ? 2 : kind == "quad" ? 4 : 0;

    if( sides == 0 )
        throw TOOL_ERROR( "create_footprint: pattern kind must be dual or quad" );

    if( pins < sides || pins % sides != 0 || pins > 1000 )
        throw TOOL_ERROR( "create_footprint: a " + kind + " pattern needs a multiple of " + std::to_string( sides )
                          + " pins" );

    if( w >= pitch )
        throw TOOL_ERROR( "create_footprint: pad_w_mm must be smaller than pitch_mm or the pads touch" );

    int per = pins / sides;

    for( int i = 0; i < per; ++i )
    {
        double   along = ( i - ( per - 1 ) / 2.0 ) * pitch;
        wxString n1 = wxString::Format( wxS( "%d" ), i + 1 );

        if( sides == 2 )
        {
            PAD* first = addPad( aFp, n1, -sx / 2, along, l, w, pad );
            addPad( aFp, wxString::Format( wxS( "%d" ), pins - i ), sx / 2, along, l, w, pad );

            // Pin 1 of a through-hole part is square so it can be found by eye
            if( pad.tht && i == 0 )
                first->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        }
        else
        {
            addPad( aFp, n1, -sx / 2, along, l, w, pad );
            addPad( aFp, wxString::Format( wxS( "%d" ), per + i + 1 ), along, sy / 2, w, l, pad );
            addPad( aFp, wxString::Format( wxS( "%d" ), 2 * per + i + 1 ), sx / 2, -along, l, w, pad );
            addPad( aFp, wxString::Format( wxS( "%d" ), 3 * per + i + 1 ), -along, -sy / 2, w, l, pad );
        }
    }

    if( aPattern.contains( "ep" ) )
    {
        const json& ep = aPattern["ep"];
        PAD_KIND    epKind;

        epKind.shape = PAD_SHAPE::RECTANGLE;
        addPad( aFp, wxString::FromUTF8( ep.value( "number", std::to_string( pins + 1 ) ) ), 0, 0, mm( ep, "w_mm" ),
                mm( ep, "h_mm" ), epKind );
    }
}


void addLine( FOOTPRINT& aFp, PCB_LAYER_ID aLayer, const BOX2I& aBox, double aWidth )
{
    PCB_SHAPE* rect = new PCB_SHAPE( &aFp, SHAPE_T::RECTANGLE );

    rect->SetStart( aBox.GetOrigin() );
    rect->SetEnd( aBox.GetEnd() );
    rect->SetLayer( aLayer );
    rect->SetStroke( STROKE_PARAMS( iu( aWidth ), LINE_STYLE::SOLID ) );
    aFp.Add( rect );
}


/// Round a box outward to the 0.01 mm grid, as courtyards are drawn.
BOX2I outward( BOX2I aBox )
{
    const int g = iu( 0.01 );
    auto      down = [g]( int v ) { return static_cast<int>( std::floor( v / double( g ) ) ) * g; };
    auto      up = [g]( int v ) { return static_cast<int>( std::ceil( v / double( g ) ) ) * g; };
    VECTOR2I  a( down( aBox.GetLeft() ), down( aBox.GetTop() ) );
    VECTOR2I  b( up( aBox.GetRight() ), up( aBox.GetBottom() ) );

    return BOX2I( a, b - a );
}

} // namespace


std::unique_ptr<FOOTPRINT> BuildFootprint( const json& aArgs )
{
    std::string name = aArgs.at( "name" ).get<std::string>();

    if( name.empty() || name.size() > 100
        || name.find_first_not_of( "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-.+" )
                   != std::string::npos )
    {
        throw TOOL_ERROR( "create_footprint: name may use letters, digits and _-.+ only" );
    }

    auto fp = std::make_unique<FOOTPRINT>( nullptr );

    fp->SetFPID( LIB_ID( PCBUDDY_FP_LIB, wxString::FromUTF8( name ) ) );
    fp->SetLibDescription( wxString::FromUTF8( aArgs.value( "description", "" ) ) );
    fp->SetReference( wxS( "REF**" ) );
    fp->SetValue( wxString::FromUTF8( name ) );

    if( aArgs.contains( "pattern" ) )
        addPattern( *fp, aArgs["pattern"] );

    for( const json& p : aArgs.value( "pads", json::array() ) )
    {
        PAD_KIND    kind;
        std::string type = p.value( "type", "smd" );

        kind.tht = type == "tht";
        kind.npth = type == "npth";
        kind.drill = p.value( "drill_mm", 0.0 );
        kind.shape = shapeArg( p.value( "shape", kind.npth ? "circle" : "roundrect" ) );

        if( type != "smd" && !kind.tht && !kind.npth )
            throw TOOL_ERROR( "create_footprint: pad type must be smd, tht or npth" );

        addPad( *fp, wxString::FromUTF8( p.value( "number", "" ) ), p.at( "x_mm" ).get<double>(),
                p.at( "y_mm" ).get<double>(), mm( p, "w_mm" ), mm( p, "h_mm" ), kind,
                p.value( "rotation_deg", 0.0 ) );
    }

    if( fp->Pads().empty() )
        throw TOOL_ERROR( "create_footprint: give a pattern or pads" );

    // Copper of two pads must not touch, or the part shorts itself
    for( size_t i = 0; i < fp->Pads().size(); ++i )
    {
        PAD* a = fp->Pads()[i];

        for( size_t j = i + 1; j < fp->Pads().size(); ++j )
        {
            PAD* b = fp->Pads()[j];

            if( a->IsOnLayer( F_Cu ) && b->IsOnLayer( F_Cu )
                && a->GetEffectiveShape( F_Cu )->Collide( b->GetEffectiveShape( F_Cu ).get(), 0 ) )
            {
                throw TOOL_ERROR( "create_footprint: pads " + a->GetNumber().ToStdString() + " and "
                                  + b->GetNumber().ToStdString() + " overlap" );
            }
        }
    }

    bool  smd = true;
    BOX2I extent;

    for( PAD* pad : fp->Pads() )
    {
        smd &= pad->GetAttribute() == PAD_ATTRIB::SMD;
        extent.Merge( pad->GetBoundingBox() );
    }

    fp->SetAttributes( smd ? FP_SMD : FP_THROUGH_HOLE );

    if( aArgs.contains( "body_w_mm" ) && aArgs.contains( "body_h_mm" ) )
    {
        VECTOR2I size( iu( mm( aArgs, "body_w_mm" ) ), iu( mm( aArgs, "body_h_mm" ) ) );
        BOX2I    body( -size / 2, size );

        addLine( *fp, F_Fab, body, 0.1 );
        extent.Merge( body );
    }

    // Pin 1 mark on the silkscreen, just outside the first pad, away from the part's middle
    PAD* first = fp->FindPadByNumber( wxS( "1" ) );

    if( !first )
        first = fp->Pads().front();

    BOX2I      p1 = first->GetBoundingBox();
    PCB_SHAPE* dot = new PCB_SHAPE( fp.get(), SHAPE_T::CIRCLE );
    VECTOR2I   at( p1.GetCenter().x > 0 ? p1.GetRight() + iu( 0.5 ) : p1.GetLeft() - iu( 0.5 ), p1.GetCenter().y );

    dot->SetStart( at );
    dot->SetEnd( at + VECTOR2I( iu( 0.15 ), 0 ) );
    dot->SetLayer( F_SilkS );
    dot->SetStroke( STROKE_PARAMS( iu( 0.12 ), LINE_STYLE::SOLID ) );
    dot->SetFilled( true );
    fp->Add( dot );
    extent.Merge( dot->GetBoundingBox() );

    BOX2I courtyard = outward( extent.GetInflated( iu( 0.25 ) ) );

    addLine( *fp, F_CrtYd, courtyard, 0.05 );

    fp->Reference().SetPosition( VECTOR2I( 0, courtyard.GetTop() - iu( 1 ) ) );
    fp->Value().SetPosition( VECTOR2I( 0, courtyard.GetBottom() + iu( 1 ) ) );
    return fp;
}


void RegisterFootprintGenTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aS, const fs::path& aProjectDir )
{
    PCBUDDY_TOOL tool;

    tool.name = "create_footprint";
    tool.description =
            "Make a new footprint when no library has the part (check search_footprints first), from the "
            "datasheet's recommended land pattern. pattern {kind dual|quad, pins, pitch_mm, span_mm (centre to "
            "centre of opposite pad rows; span_y_mm for the top/bottom rows of a quad), pad_l_mm (across the "
            "row), pad_w_mm (along it), type smd|tht, drill_mm, ep {w_mm,h_mm,number} for a thermal pad} numbers "
            "pads counter-clockwise from the top of the left row. pads [{number, x_mm, y_mm, w_mm, h_mm, shape "
            "rect|roundrect|circle|oval, type smd|tht|npth, drill_mm, rotation_deg}] adds any others (y grows "
            "down, origin at the part centre). body_w_mm/body_h_mm draw the body on the fab layer. A courtyard "
            "and pin 1 mark are added. Saved as PCBuddy:name in <project>/PCBuddy.pretty, which is added to the "
            "project's footprint libraries; place it with add_footprint or set it as a symbol's footprint. "
            "overwrite replaces an earlier one.";
    tool.inputSchema = json::parse( R"({"type":"object","properties":{"name":{"type":"string"},)"
                                    R"("description":{"type":"string"},"pattern":{"type":"object"},)"
                                    R"("pads":{"type":"array","items":{"type":"object"}},)"
                                    R"("body_w_mm":{"type":"number"},"body_h_mm":{"type":"number"},)"
                                    R"("overwrite":{"type":"boolean"}},"required":["name"]})" );
    tool.edits = true; // writes the project's library, so not in Plan mode
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [&aS, aProjectDir]( const json& aArgs )
    {
        std::unique_ptr<FOOTPRINT> fp;

        try
        {
            fp = BuildFootprint( aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "create_footprint: bad arguments: " ) + e.what() );
        }

        if( aProjectDir.empty() )
            throw TOOL_ERROR( "create_footprint: save the project first" );

        fs::path    lib = aProjectDir / ( std::string( PCBUDDY_FP_LIB ) + ".pretty" );
        std::string name = fp->GetFPID().GetLibItemName().wx_str().ToStdString();
        fs::path    file = lib / ( name + ".kicad_mod" );

        if( fs::exists( file ) && !aArgs.value( "overwrite", false ) )
            throw TOOL_ERROR( "create_footprint: PCBuddy:" + name + " exists; pass overwrite or pick another name" );

        try
        {
            IO_RELEASER<PCB_IO> io( PCB_IO_MGR::FindPlugin( PCB_IO_MGR::KICAD_SEXP ) );

            if( !fs::exists( lib ) )
                io->CreateLibrary( wxString( lib.string() ) );

            io->FootprintSave( wxString( lib.string() ), fp.get() );
        }
        catch( const IO_ERROR& e )
        {
            throw TOOL_ERROR( "create_footprint: cannot save: " + e.What().ToStdString() );
        }

        LIBRARY_MANAGER& manager = Pgm().GetLibraryManager();
        wxFileName       tableFile( wxString( aProjectDir.string() ), wxS( "fp-lib-table" ) );

        // A project without a footprint table has nowhere to register the library
        if( !tableFile.FileExists() )
        {
            wxFFile out( tableFile.GetFullPath(), wxS( "w" ) );

            if( !out.IsOpened() || !out.Write( wxS( "(fp_lib_table\n  (version 7)\n)\n" ) ) )
                throw TOOL_ERROR( "create_footprint: cannot write " + tableFile.GetFullPath().ToStdString() );

            out.Close();
            manager.LoadProjectTables( wxString( aProjectDir.string() ), { LIBRARY_TABLE_TYPE::FOOTPRINT } );
        }

        std::optional<LIBRARY_TABLE*> table = manager.Table( LIBRARY_TABLE_TYPE::FOOTPRINT,
                                                             LIBRARY_TABLE_SCOPE::PROJECT );
        bool                          registered = false;

        if( table && *table && !( *table )->HasRow( PCBUDDY_FP_LIB ) )
        {
            LIBRARY_TABLE_ROW& row = ( *table )->InsertRow();

            row.SetNickname( PCBUDDY_FP_LIB );
            row.SetURI( wxString( "${KIPRJMOD}/" ) + PCBUDDY_FP_LIB + ".pretty" );
            row.SetType( PCB_IO_MGR::ShowType( PCB_IO_MGR::KICAD_SEXP ) );
            row.SetDescription( wxS( "Footprints made by PCBuddy" ) );

            bool saved = true;
            ( *table )->Save().map_error( [&]( const LIBRARY_ERROR& ) { saved = false; } );

            if( !saved )
                throw TOOL_ERROR( "create_footprint: saved " + file.string()
                                  + " but could not add PCBuddy.pretty to the project library table" );

            manager.LoadProjectTables( wxString( aProjectDir.string() ), { LIBRARY_TABLE_TYPE::FOOTPRINT } );
            registered = true;
        }

        // The library may be loaded already; reload it so the new footprint can be found
        if( aS.board )
        {
            if( FOOTPRINT_LIBRARY_ADAPTER* adapter = PROJECT_PCB::FootprintLibAdapter( aS.board->GetProject() ) )
                adapter->ReloadLibraryEntry( PCBUDDY_FP_LIB, LIBRARY_TABLE_SCOPE::PROJECT );
        }

        BOX2I box = fp->GetBoundingBox( false );

        return json{ { "footprint", std::string( PCBUDDY_FP_LIB ) + ":" + name },
                     { "file", file.string() },
                     { "pads", fp->Pads().size() },
                     { "size_mm", { pcbIUScale.IUTomm( box.GetWidth() ), pcbIUScale.IUTomm( box.GetHeight() ) } },
                     { "library_added", registered } };
    };

    aTools.Register( std::move( tool ) );
}
