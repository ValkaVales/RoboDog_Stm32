#include "gait_generator.h"
#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>
#include <math.h>
#include <cmath>


// Touchdown handling. The planned trajectory assumes the ground is exactly where the gait frame
// says it is. It never is: on a descent it is lower, on a bump it is higher. This is where the
// foot sensor turns that plan into something that survives contact with reality.
//
//   - Swing, contact reported in the last third: the foot has met the ground early. Stop lowering
//     it: hold z where it is for the rest of the swing (x, y continue to their target).
//   - Stance, no contact yet: the foot is hanging. Lower it at probe_rate until contact, up to
//     probe_max. Once contact appears the depth is latched for the rest of the stance.
//   - Next swing: everything resets.
Vector3 GaitGenerator::applyGroundProbe( DogLegId leg_id, GaitPhaseInfo const& phase_info, double global_time, Vector3 const& target ) const
{
  if ( !touchdown_enabled )
    return target;

  const int i = static_cast<int>( leg_id );

  Vector3 p = target;

  if ( phase_info.is_swing )
  {
    if ( !was_swing[i] )
    {
      // fresh swing: forget everything about the previous stance
      probe_z_m[i]     = REAL_ZERO;
      probe_latched[i] = false;
      was_swing[i]     = true;
    }

    // Early touchdown: only trust it late in the swing, a contact flag in the first half of a
    // swing is either noise or the foot never having left the ground.
    if ( foot_contact[i] && phase_info.local_phase > (Real)0.66 && !probe_latched[i] )
    {
      // Remember the height at which the ground was met. The arc still wants to descend from
      // here; it must not.
      touch_z_m[i]     = p.z - probe_press_m;
      probe_latched[i] = true;
    }

    if ( probe_latched[i] && p.z < touch_z_m[i] )
      p.z = touch_z_m[i];

    return p;
  }

  // ----- stance -----
  // A leg first seen in stance with no history (right after a reset, or a start phase that puts
  // it mid-stance) counts as having just landed. Without this, stance_start_time is whatever it
  // was and the "elapsed" below is the whole controller clock - the foot dives to probe_max at
  // once, on every reset, on all four legs. That is what a robot squatting 8 cm looks like.
  if ( stance_start_time[i] < 0.0 )
  {
    stance_start_time[i] = global_time;
    probe_latched[i]     = foot_contact[i];
    probe_z_m[i]         = foot_contact[i] ? -probe_press_m : REAL_ZERO;
  }

  if ( was_swing[i] )
  {
    was_swing[i]         = false;
    stance_start_time[i] = global_time;

    // Early touchdown carries over: the foot stays at the height it found, which is ABOVE the
    // planned stance height, so the offset here is positive.
    probe_z_m[i] = probe_latched[i] ? ( touch_z_m[i] - p.z ) : REAL_ZERO;
  }

  if ( !probe_latched[i] )
  {
    if ( foot_contact[i] )
    {
      probe_latched[i] = true; // found it - keep this depth, plus the press-in, for the rest of the stance
      probe_z_m[i]    -= probe_press_m;
    }
    else
    {
      const Real elapsed = (Real)( global_time - stance_start_time[i] );
      Real depth = -probe_rate_m_s * elapsed;

      if ( depth < -probe_max_m )
        depth = -probe_max_m;

      probe_z_m[i] = depth;
    }
  }

  p.z += probe_z_m[i];

  return p;
}

