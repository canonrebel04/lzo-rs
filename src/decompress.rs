//! Pure Rust port of LZO1X decompressor (lzo1x_decompress_safe).
//!
//! Ported from LZO 2.10 `src/lzo1x_d.ch` + `src/lzo1_d.ch` + `src/config1x.h`.
//! Uses an explicit state machine mapping to the C goto labels.
//! Byte-identical output to the C reference. GPL-2.0-or-later.

pub const LZO_E_OK: i32 = 0;
pub const LZO_E_ERROR: i32 = -1;
pub const LZO_E_INPUT_OVERRUN: i32 = -4;
pub const LZO_E_OUTPUT_OVERRUN: i32 = -5;
pub const LZO_E_LOOKBEHIND_OVERRUN: i32 = -6;
pub const LZO_E_INPUT_NOT_CONSUMED: i32 = -8;

// Offset constants from config1x.h
const M2_MAX_OFFSET: usize = 0x0800;

/// Decompress LZO1X data with full overrun testing (safe variant).
pub fn decompress_safe(input: &[u8], max_out: usize) -> Result<Vec<u8>, i32> {
    let mut out = Vec::with_capacity(max_out.min(input.len() * 4 + 1024));
    let ret = decompress_safe_into(input, &mut out, max_out)?;
    out.truncate(ret);
    Ok(out)
}

/// Decompress into an existing buffer. Returns the number of bytes written.
pub fn decompress_safe_into(input: &[u8], out: &mut Vec<u8>, max_out: usize) -> Result<usize, i32> {
    let ip_end = input.len();
    let op_end = max_out;
    let mut ip = 0usize;
    let mut op = out.len();

    if out.capacity() < max_out {
        out.reserve(max_out - out.capacity());
    }

    // State machine states mapping to C goto labels.
    // Error states are returned directly from the need_ip!/need_op!/test_lb!
    // macros (not via state transitions) to avoid nested-loop continue bugs.
    #[derive(Clone, Copy, PartialEq)]
    enum State {
        Start,
        MainLoop,
        FirstLiteralRun,
        Match,
        MatchDone,
        MatchNext,
        EofFound,
    }

    let mut state = State::Start;
    let mut t: usize = 0;
    let mut m_pos: usize = 0;

    // These macros return directly from the function on error, which is
    // safe regardless of loop nesting level (unlike `continue` which would
    // target the innermost loop).
    macro_rules! need_ip {
        ($n:expr) => {
            if ip_end - ip < $n {
                out.truncate(op);
                return Err(LZO_E_INPUT_OVERRUN);
            }
        };
    }
    macro_rules! need_op {
        ($n:expr) => {
            if op_end - op < $n {
                out.truncate(op);
                return Err(LZO_E_OUTPUT_OVERRUN);
            }
        };
    }
    macro_rules! test_lb {
        ($mp:expr) => {
            if $mp >= op {
                out.truncate(op);
                return Err(LZO_E_LOOKBEHIND_OVERRUN);
            }
        };
    }

    loop {
        match state {
            State::Start => {
                need_ip!(1);
                if input[ip] > 17 {
                    t = input[ip] as usize - 17;
                    ip += 1;
                    if t < 4 {
                        state = State::MatchNext;
                    } else {
                        need_op!(t);
                        need_ip!(t + 3);
                        for _ in 0..t {
                            out.push(input[ip]);
                            op += 1;
                            ip += 1;
                        }
                        state = State::FirstLiteralRun;
                    }
                } else {
                    state = State::MainLoop;
                }
            }

            State::MainLoop => {
                need_ip!(1);
                t = input[ip] as usize;
                ip += 1;
                if t >= 16 {
                    state = State::Match;
                } else {
                    // Literal run
                    if t == 0 {
                        loop {
                            need_ip!(1);
                            if input[ip] != 0 {
                                break;
                            }
                            t += 255;
                            ip += 1;
                        }
                        need_ip!(1);
                        t += 15 + input[ip] as usize;
                        ip += 1;
                    }
                    // Copy literals (t+3 bytes)
                    need_op!(t + 3);
                    need_ip!(t + 3);
                    for _ in 0..t + 3 {
                        out.push(input[ip]);
                        op += 1;
                        ip += 1;
                    }
                    state = State::FirstLiteralRun;
                }
            }

            State::FirstLiteralRun => {
                need_ip!(1);
                t = input[ip] as usize;
                ip += 1;
                if t >= 16 {
                    state = State::Match;
                } else {
                    // M1 match after literal run
                    need_ip!(1);
                    m_pos = op - (1 + M2_MAX_OFFSET) - (t >> 2) - ((input[ip] as usize) << 2);
                    ip += 1;
                    test_lb!(m_pos);
                    need_op!(3);
                    out.push(out[m_pos]);
                    out.push(out[m_pos + 1]);
                    out.push(out[m_pos + 2]);
                    op += 3;
                    state = State::MatchDone;
                }
            }

            State::Match => {
                if t >= 64 {
                    // M2 match
                    need_ip!(1);
                    m_pos = op - 1 - ((t >> 2) & 7) - ((input[ip] as usize) << 3);
                    ip += 1;
                    t = (t >> 5) - 1;
                    test_lb!(m_pos);
                    need_op!(t + 2);
                    let mut mp = m_pos;
                    for _ in 0..t + 2 {
                        out.push(out[mp]);
                        op += 1;
                        mp += 1;
                    }
                    state = State::MatchDone;
                } else if t >= 32 {
                    // M3 match
                    t &= 31;
                    if t == 0 {
                        loop {
                            need_ip!(1);
                            if input[ip] != 0 {
                                break;
                            }
                            t += 255;
                            ip += 1;
                        }
                        need_ip!(1);
                        t += 31 + input[ip] as usize;
                        ip += 1;
                    }
                    need_ip!(2);
                    m_pos = op - 1 - ((input[ip] as usize) >> 2) - ((input[ip + 1] as usize) << 6);
                    ip += 2;
                    test_lb!(m_pos);
                    need_op!(t + 2);
                    let mut mp = m_pos;
                    for _ in 0..t + 2 {
                        out.push(out[mp]);
                        op += 1;
                        mp += 1;
                    }
                    state = State::MatchDone;
                } else if t >= 16 {
                    // M4 match
                    m_pos = op - ((t & 8) << 11);
                    t &= 7;
                    if t == 0 {
                        loop {
                            need_ip!(1);
                            if input[ip] != 0 {
                                break;
                            }
                            t += 255;
                            ip += 1;
                        }
                        need_ip!(1);
                        t += 7 + input[ip] as usize;
                        ip += 1;
                    }
                    need_ip!(2);
                    m_pos = m_pos - ((input[ip] as usize) >> 2) - ((input[ip + 1] as usize) << 6);
                    ip += 2;
                    if m_pos == op {
                        state = State::EofFound;
                        continue;
                    }
                    m_pos -= 0x4000;
                    test_lb!(m_pos);
                    need_op!(t + 2);
                    let mut mp = m_pos;
                    for _ in 0..t + 2 {
                        out.push(out[mp]);
                        op += 1;
                        mp += 1;
                    }
                    state = State::MatchDone;
                } else {
                    // M1 match (t < 16, entered from MatchNext)
                    need_ip!(1);
                    m_pos = op - 1 - (t >> 2) - ((input[ip] as usize) << 2);
                    ip += 1;
                    test_lb!(m_pos);
                    need_op!(2);
                    out.push(out[m_pos]);
                    out.push(out[m_pos + 1]);
                    op += 2;
                    state = State::MatchDone;
                }
            }

            State::MatchDone => {
                // t = ip[-2] & 3
                if ip < 2 {
                    out.truncate(op);
                    return Err(LZO_E_INPUT_OVERRUN);
                }
                t = (input[ip - 2] as usize) & 3;
                if t == 0 {
                    state = State::MainLoop;
                } else {
                    state = State::MatchNext;
                }
            }

            State::MatchNext => {
                // Copy t literals (1-3), then read next token and go to Match
                need_op!(t);
                need_ip!(t + 1);
                for _ in 0..t {
                    out.push(input[ip]);
                    op += 1;
                    ip += 1;
                }
                need_ip!(1);
                t = input[ip] as usize;
                ip += 1;
                state = State::Match;
            }

            State::EofFound => {
                out.truncate(op);
                if ip == ip_end {
                    return Ok(op);
                } else if ip < ip_end {
                    return Err(LZO_E_INPUT_NOT_CONSUMED);
                } else {
                    return Err(LZO_E_INPUT_OVERRUN);
                }
            }
        }
    }
}
