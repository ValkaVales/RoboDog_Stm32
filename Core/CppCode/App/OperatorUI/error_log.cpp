#include <App/OperatorUI/error_log.h>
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

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();

  char* dst = lines[ total % LINES ];
  strncpy( dst, msg, LINE_LEN - 1 );
  dst[LINE_LEN - 1] = '\0';

  // One screen line: cut at the first line break.
  for ( char* p = dst; *p; ++p )
    if ( *p == '\r' || *p == '\n' )
    {
      *p = '\0';
      break;
    }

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
