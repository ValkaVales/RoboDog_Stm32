#include "screen_text.h"
#include <string.h>


static const size_t WORK_LEN = 160;  // the longest messages are ~170 characters; past this nothing would survive step 5 anyway
static const size_t MIN_HEAD = 16;   // step 5 never leaves less than this

static bool isLetter( char c ) { return ( c >= 'a' && c <= 'z' ) || ( c >= 'A' && c <= 'Z' ) || c == '_'; }
static bool isDigit ( char c ) { return c >= '0' && c <= '9'; }

// Replaces every `from` by `to` (never longer than `from`). whole_word: only where `from` is not part of a longer word.
static void replaceAll( char* s, char const* from, char const* to, bool whole_word )
{
  const size_t lf = strlen( from );
  const size_t lt = strlen( to );

  for ( char* p = strstr( s, from ); p; p = strstr( p, from ) )
  {
    if ( whole_word && ( ( p > s && isLetter( p[-1] ) ) || isLetter( p[lf] ) ) )
    {
      ++p;
      continue;
    }

    memcpy( p, to, lt );
    memmove( p + lt, p + lf, strlen( p + lf ) + 1 );
    p += lt;
  }
}

// "from" at the very start only.
static void replacePrefix( char* s, char const* from, char const* to )
{
  const size_t lf = strlen( from );
  if ( strncmp( s, from, lf ) != 0 )
    return;

  const size_t lt = strlen( to );
  memcpy( s, to, lt );
  memmove( s + lt, s + lf, strlen( s + lf ) + 1 );
}

// " (CAN1 #5)" goes; a bare "CAN1 #5" (a drive without a name) becomes "CAN1#5".
static void dropDriveAddresses( char* s )
{
  for ( char* p = strstr( s, "CAN" ); p; p = strstr( p, "CAN" ) )
  {
    // CAN<digit> #<digits>
    if ( !( isDigit( p[3] ) && p[4] == ' ' && p[5] == '#' && isDigit( p[6] ) ) )
    {
      p += 3;
      continue;
    }

    char* end = p + 6;
    while ( isDigit( *end ) )
      ++end;

    if ( p >= s + 2 && p[-1] == '(' && p[-2] == ' ' && *end == ')' )
    {
      char* from = p - 2;                                 // " (CAN1 #5)"
      memmove( from, end + 1, strlen( end + 1 ) + 1 );
      p = from;
    }
    else
    {
      memmove( p + 4, p + 5, strlen( p + 5 ) + 1 );       // "CAN1 #5" -> "CAN1#5"
      p += 4;
    }
  }
}

// "../CppCode/RobotDog/robot_dog.cpp:812 ..." -> "robot_dog.cpp:812 ...": the first word, if it is a path.
static void pathToFileName( char* s )
{
  char* word_end = s;
  while ( *word_end && *word_end != ' ' )
    ++word_end;

  char* last_sep = nullptr;
  for ( char* p = s; p < word_end; ++p )
    if ( *p == '/' || *p == '\\' )
      last_sep = p;

  if ( last_sep )
    memmove( s, last_sep + 1, strlen( last_sep + 1 ) + 1 );
}

// The last `c` in [s, end), or nullptr.
static char* strrchr_limited( char* s, char* end, char c )
{
  for ( char* p = end; p > s; )
    if ( *--p == c )
      return p;
  return nullptr;
}

static void collapseSpaces( char* s )
{
  char* w = s;
  bool space = true; // drops leading spaces too
  for ( char* r = s; *r; ++r )
  {
    const bool is_space = *r == ' ' || *r == '\t';
    if ( is_space && space )
      continue;
    *w++ = is_space ? ' ' : *r;
    space = is_space;
  }
  if ( w > s && w[-1] == ' ' )
    --w;
  *w = '\0';
}

// Does s[from..to) name a leg - "FR", "(FR Abd)": a group like that is the point of the message, not a detail.
static bool namesLeg( char const* from, char const* to )
{
  for ( char const* p = from; p + 1 < to; ++p )
    if ( ( p[0] == 'F' || p[0] == 'R' ) && ( p[1] == 'L' || p[1] == 'R' )
      && ( p == from || !isLetter( p[-1] ) ) && ( p + 2 >= to || !isLetter( p[2] ) ) )
      return true;
  return false;
}

// Step 5b: a "(...)" group at the very end (with the space before it), if it is not about a leg and leaves at least MIN_HEAD
// characters. Only at the end: in the middle of a sentence it is part of it ("cannot reach (12, 4, -338) mm").
static bool dropTrailingDetailGroup( char* s )
{
  const size_t len = strlen( s );
  if ( len == 0 || s[len - 1] != ')' )
    return false;

  char* close = s + len;
  char* open  = strrchr_limited( s, close - 1, '(' );
  if ( !open || (size_t)( open - s ) < MIN_HEAD || namesLeg( open, close ) )
    return false;

  char* from = ( open > s && open[-1] == ' ' ) ? open - 1 : open;
  *from = '\0';
  return true;
}

// Step 5: the last " - " / "; " / ". " / "! " that leaves at least MIN_HEAD characters, or nullptr.
static char* lastExplanation( char* s )
{
  char* best = nullptr;
  for ( char* p = s + MIN_HEAD; *p; ++p )
    if ( ( p[0] == ' ' && p[1] == '-' && p[2] == ' ' )
      || ( ( p[0] == ';' || p[0] == '.' || p[0] == '!' ) && p[1] == ' ' ) )
      best = p;
  return best;
}

void compactForScreen( char const* in, char* out, size_t out_size, size_t max_chars )
{
  if ( !out || out_size == 0 )
    return;

  char s[WORK_LEN];
  strncpy( s, in ? in : "", sizeof(s) - 1 );
  s[ sizeof(s) - 1 ] = '\0';

  // Tabs, line breaks: one line.
  for ( char* p = s; *p; ++p )
    if ( *p == '\r' || *p == '\n' || *p == '\t' )
      *p = ' ';

  // 2. who said it (first: the names below would change these words)
  pathToFileName( s );
  static char const* const PREFIXES[][2] = {
    { "RobotDog::"       , ""        },
    { "RobotDog: "       , ""        },
    { "RobotDog_Leg::"   , ""        },
    { "Startup: "        , ""        },
    { "LegActuatorsGim: ", ""        },
    { "ODriveAxis::"        , ""        },
    { "LegCalibration: " , "Calib: " },
    { "BatteryGuard: "   , "Battery: " },
    { "MyCan::"          , "CAN "    },
    { "App: "            , ""        },
  };
  for ( auto const& p : PREFIXES )
    replacePrefix( s, p[0], p[1] );

  // 1. names
  dropDriveAddresses( s );
  replaceAll( s, "Front Left" , "FL", false );
  replaceAll( s, "Front Right", "FR", false );
  replaceAll( s, "Rear Left"  , "RL", false );
  replaceAll( s, "Rear Right" , "RR", false );
  replaceAll( s, "leg FL", "FL", false );
  replaceAll( s, "leg FR", "FR", false );
  replaceAll( s, "leg RL", "RL", false );
  replaceAll( s, "leg RR", "RR", false );
  replaceAll( s, "abduction", "Abd" , true );
  replaceAll( s, "hip"      , "Hip" , true );
  replaceAll( s, "knee"     , "Knee", true );

  // 3. long words
  replaceAll( s, "heartbeat", "HB" , true );
  replaceAll( s, "encoder"  , "enc", true );

  // 4. spaces
  replaceAll( s, " -- ", " - ", false );
  collapseSpaces( s );

  // 5. the explanation, from the end
  while ( strlen( s ) > max_chars )
  {
    char* cut = lastExplanation( s );
    if ( !cut )
      break;
    *cut = '\0';
    collapseSpaces( s );
  }

  // 5b. a detail in brackets at the end ("(age 612 ms)"), but never one that names the leg ("(FR)")
  while ( strlen( s ) > max_chars && dropTrailingDetailGroup( s ) )
    collapseSpaces( s );

  // 6. cut
  if ( strlen( s ) > max_chars && max_chars > 1 )
  {
    s[ max_chars - 1 ] = '~';
    s[ max_chars ] = '\0';
  }

  strncpy( out, s, out_size - 1 );
  out[ out_size - 1 ] = '\0';
}
