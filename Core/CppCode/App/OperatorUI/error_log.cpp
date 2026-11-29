#include <App/OperatorUI/error_log.h>
#include "UI/screen_text.h"
#include "main.h"
#include "Dbg/dbg.h"
#include <string.h>


static ErrorLog* g_error_log = nullptr;

#ifdef DBG_HAS_ERROR_HOOK
static void onLogErr( char const* msg )
{
  if ( g_error_log )
    g_error_log->push( msg );
}
#endif


ErrorLog::ErrorLog()
{
  memset( lines, 0, sizeof(lines) );
}

void ErrorLog::push( char const* msg )
{
  if ( !msg )
    return;

  // The screen's own, short version of the line (the UART has had the full one): "FR Abd: no position target sent for 120 ms".
  // Made before the critical section - it only works on its own stack buffer.
  char line[LINE_LEN];
  compactForScreen( msg, line, sizeof(line), LINE_LEN - 1 );

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();

  memcpy( lines[ total % LINES ], line, LINE_LEN );

  total = total + 1;

  __set_PRIMASK( primask );
}

bool ErrorLog::copyLine( int age, char* out, size_t out_size ) const
{
  if ( out_size == 0 )
    return false;

  out[0] = '\0';

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();

  const u32 n = total;
  const bool exists = age >= 0 && age < LINES && (u32)age < n;

  if ( exists )
  {
    strncpy( out, lines[ (n - 1 - (u32)age) % LINES ], out_size - 1 );
    out[out_size - 1] = '\0';
  }

  __set_PRIMASK( primask );
  return exists;
}

void ErrorLog::attachToLogErr()
{
  g_error_log = this;

#ifdef DBG_HAS_ERROR_HOOK
  setLogErrorHook( onLogErr );
#else
  logg( "ErrorLog: Dbg has no error hook (DBG_HAS_ERROR_HOOK) - only the robot's own fault reaches the screen" );
#endif
}
