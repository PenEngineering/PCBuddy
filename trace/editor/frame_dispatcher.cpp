/*
 * This program source code file is part of Trace, a fork of KiCad.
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

#include <trace/editor/frame_dispatcher.h>

#include <eda_draw_frame.h>
#include <tool/actions.h>
#include <widgets/ui_common.h>

#include <wx/timer.h>
#include <wx/window.h>


FRAME_DISPATCHER::FRAME_DISPATCHER( EDA_DRAW_FRAME* aFrame ) :
        GATED_DISPATCHER(
                [aFrame]( TASK aTask ) { aFrame->CallAfter( std::move( aTask ) ); },
                [aFrame]( TASK aTask, std::chrono::milliseconds aDelay )
                {
                    aFrame->CallAfter(
                            [aFrame, aTask = std::move( aTask ), aDelay]()
                            {
                                // wxTimer-backed one-shot on the UI thread
                                wxTimer* timer = new wxTimer();
                                timer->Bind( wxEVT_TIMER,
                                             [timer, aTask]( wxTimerEvent& )
                                             {
                                                 aTask();
                                                 delete timer;
                                             } );
                                timer->StartOnce( static_cast<int>( aDelay.count() ) );
                            } );
                },
                [aFrame]()
                {
                    return !aFrame->IsCurrentTool( ACTIONS::selectionTool ) || KIUI::IsModalDialogFocused()
                           || wxWindow::GetCapture() != nullptr;
                } )
{
}
