#include "dbg_screen_logger.h"


DbgScreenLogger* g_dbg_screen_logger = nullptr;


DbgScreenLogger::DbgScreenLogger( MyGraphics& gr )
  : gr ( gr )
  , txt ( gr, 0, 0, 320, 240, COLOR_WHITE, COLOR_BLACK, COLOR_BLACK, MyFont::FONT_7_10, GrFlags::GRF_DIRECT )
{
}

void DbgScreenLogger::log( char const *s )
{
  gr.fillRect( 0, 0, 320, 240, COLOR_BLACK, false );
  txt.addTextLine( s );
}

