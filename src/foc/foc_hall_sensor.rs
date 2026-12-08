// lookup table from the raw hall state. The given raw hall state is used as index in this lookup table
// -1 indicates invalid hall state
//                                  0  1  2  3  4  5  6   7
const HALL_STATE_TABLE: [i8; 8] = [-1, 0, 2, 1, 4, 5, 3, -1];

/// Helper struct with a lookup table for transfroming the raw hall state into a logtical hall state
pub struct FocHallSensor {}

impl FocHallSensor {
  /// Calculate from the raw hall state, the logical hall state 0-1-2-3-4-5
  /// The given raw state is the hall sensor state in the first 3 bits. Valid transitions are  1, 3, 2 ,6 ,4 ,5
  /// The returned logical state is 0, 1, 2, 3, 4, 5  or -1 if invalid
  /// The function is inlined
  #[inline]
  pub fn calc_hall_state(raw_state: usize) -> i8 {
    if raw_state > 7 { -1 } else { HALL_STATE_TABLE[raw_state] }
  }
}
