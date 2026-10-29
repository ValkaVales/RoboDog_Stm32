#pragma once

#include "Display/MyGraphics/my_graphics.h"
#include "Display/UI/ui_self_scrolling_text.h"


class DbgScreenLogger
{
private:
  MyGraphics& gr;
  UiSelfScrollingText txt;

public:
  DbgScreenLogger( MyGraphics& gr );

  void log( char const *s );
};


extern DbgScreenLogger* g_dbg_screen_logger;

