#pragma once

#include <zygo/core/types.h>
#include <stddef.h>

using namespace zygo;


// The last few error lines, for the screen.
//
// push() is called from the logErr() hook - i.e. from ANY context, interrupts included - so it only copies the text into
// a fixed ring under a short critical section: no heap, no drawing, no waiting. The screen reads the lines later,
// from the main loop, at its own pace.
// What it keeps is the screen's short version of the line (UI/screen_text.h): the leg and joint as "FR Abd", no "RobotDog: " in front,
// the explanation dropped if the line is too long - one line of 45 characters. The UART has had the full message.
class ErrorLog
{
public:
  static const int LINES    = 8;
  static const int LINE_LEN = 46; // 320 px / 7 px per FONT_7_10 character = 45 characters + '\0'

private:
  char lines[LINES][LINE_LEN];
  volatile u32 total = 0; // every error since boot; also the "something changed" counter

public:
  ErrorLog();

  void push( char const* msg );

  u32 totalCount() const { return total; }

  // age 0 = the newest line. Returns false if there is no such line yet.
  bool copyLine( int age, char* out, size_t out_size ) const;

  // Routes every logErr() (and so DOG_LOG_ERR, MyAssert, the ODriveAxis and CAN errors) into this log.
  // Needs the error hook in Dbg/dbg.h (DBG_HAS_ERROR_HOOK); without it only what the App pushes itself gets here.
  void attachToLogErr();
};
