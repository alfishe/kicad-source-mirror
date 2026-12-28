/// @file kopenapi_pcb_glow.h
/// @brief Board editor side of the GUI glow (kicadopenapi_glow_view.h); no frame headless
#ifndef KOPENAPI_PCB_GLOW_H
#define KOPENAPI_PCB_GLOW_H

#include <kicadopenapi_glow_view.h>
#include "kopenapi_pcb.h"

#include <base_units.h>
#include <board.h>
#include <kiway.h>
#include <pcb_edit_frame.h>


struct PCB_GLOW_TRAITS
{
    using FRAME = PCB_EDIT_FRAME;

    static FRAME* Frame( KIWAY* aKiway )
    {
        return aKiway ? dynamic_cast<PCB_EDIT_FRAME*>( aKiway->Player( FRAME_PCB_EDITOR, false ) ) : nullptr;
    }

    static EDA_ITEM* Resolve( FRAME* aFrame, const KIID& aId )
    {
        return aFrame->GetBoard() ? aFrame->GetBoard()->ResolveItem( aId, true ) : nullptr;
    }

    static void Brighten( FRAME* aFrame, EDA_ITEM* aItem, bool aOn ) { KopenapiPcbBrighten( aFrame, aItem, aOn ); }

    static bool Shown( FRAME* aFrame, EDA_ITEM* aItem ) { return KopenapiPcbOnShownLayer( aFrame, aItem ); }

    static BOX2I Box( EDA_ITEM* aItem ) { return aItem->GetBoundingBox(); }

    static int Mm() { return pcbIUScale.mmToIU( 1.0 ); }

    static void ItemColour( FRAME*, bool, std::optional<KIGFX::COLOR4D>& ) {}
};

#endif
