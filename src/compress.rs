//! Pure Rust port of LZO1X-1 compressor (lzo1x_1_compress).
//!
//! Ported from LZO 2.10 `src/lzo1x_c.ch` + `src/lzo1x_1.c` + `src/lzo_dict.h`.
//! Uses the deterministic code path (LZO_DETERMINISTIC=1, LZO_DICT_USE_PTR=0,
//! lzo_dict_t=u16). Byte-identical output to the C reference.
//! GPL-2.0-or-later.

// Constants from config1x.h
const M2_MAX_LEN: usize = 8;
const M2_MAX_OFFSET: usize = 0x0800;
const M3_MAX_LEN: usize = 33;
const M3_MAX_OFFSET: usize = 0x4000;
const M4_MAX_LEN: usize = 9;
const M3_MARKER: u8 = 32;
const M4_MARKER: u8 = 16;

// Dictionary constants from lzo1x_1.c
const D_BITS: u32 = 14;
const D_SIZE: usize = 1 << D_BITS;
const D_MASK: u64 = (1 << D_BITS) - 1;

/// Hash: DINDEX(dv) = ((0x1824429d * dv) >> (32 - D_BITS)) & D_MASK
#[inline(always)]
fn dindex(dv: u32) -> usize {
    ((0x1824429du64.wrapping_mul(dv as u64)) >> (32 - D_BITS) & D_MASK) as usize
}

#[inline(always)]
fn get_le32(data: &[u8], pos: usize) -> u32 {
    u32::from_le_bytes([data[pos], data[pos + 1], data[pos + 2], data[pos + 3]])
}

#[inline(always)]
fn get_le64(data: &[u8], pos: usize) -> u64 {
    u64::from_le_bytes([
        data[pos], data[pos + 1], data[pos + 2], data[pos + 3],
        data[pos + 4], data[pos + 5], data[pos + 6], data[pos + 7],
    ])
}

/// Core compression over the full input buffer.
/// `chunk_start` is the absolute offset where this chunk begins.
/// `chunk_len` is the length of this chunk.
/// `ti` is the trailing literal count from the previous chunk.
/// Returns (trailing_literal_count, bytes_written).
fn do_compress(
    input: &[u8],
    chunk_start: usize,
    chunk_len: usize,
    out: &mut Vec<u8>,
    ti: usize,
    dict: &mut [u16],
) -> (usize, usize) {
    let out_start = out.len();
    let chunk_end = chunk_start + chunk_len;
    let ip_end = if chunk_len >= 20 { chunk_end - 20 } else { chunk_start };

    // ip starts at chunk_start, adjusted by ti
    let mut ip = chunk_start + if ti < 4 { 4 - ti } else { 0 };
    // ii starts at chunk_start (can go before via ii -= ti, using signed arithmetic)
    let mut ii = chunk_start as isize;
    let mut ti = ti;

    // C control flow:
    //   entry → literal: (ip += skip) → next: (check match)
    //   match fail → goto literal (apply skip)
    //   match success → encode → goto next (NO skip)
    let mut skip_literal = true; // first entry goes through literal:

    'outer: loop {
        // ===== Find next match =====
        let m_pos: usize;
        let m_off: usize;
        loop {
            if skip_literal {
                // literal:
                ip += 1 + ((ip as isize - ii) >> 5) as usize;
                skip_literal = false;
            }
            // next:
            if ip >= ip_end {
                break 'outer;
            }
            let dv = get_le32(input, ip);
            let di = dindex(dv);
            let saved_off = dict[di] as usize;
            // UPDATE_I: dict[dindex] = ip - chunk_start (offset within chunk)
            dict[di] = (ip - chunk_start) as u16;

            // GINDEX: m_pos = chunk_start + dict[dindex]
            // Safety: saved_off must be within the chunk and before ip
            if saved_off >= ip - chunk_start || chunk_start + saved_off + 4 > input.len() {
                skip_literal = true; // goto literal
                continue;
            }
            let mp = chunk_start + saved_off;

            if get_le32(input, mp) != dv {
                skip_literal = true; // goto literal
                continue;
            }

            m_pos = mp;
            m_off = ip - mp;
            break;
        }

        // ===== Match found: encode pending literals =====
        ii -= ti as isize;
        ti = 0;

        {
            let t = (ip as isize - ii) as usize;
            if t != 0 {
                let ii_usize = ii as usize;
                if t <= 3 {
                    let idx = out.len() - 2;
                    out[idx] |= t as u8;
                    out.extend_from_slice(&input[ii_usize..ii_usize + t]);
                } else if t <= 18 {
                    out.push((t - 3) as u8);
                    out.extend_from_slice(&input[ii_usize..ii_usize + t]);
                } else {
                    let mut tt = t - 18;
                    out.push(0);
                    while tt > 255 {
                        tt -= 255;
                        out.push(0);
                    }
                    out.push(tt as u8);
                    out.extend_from_slice(&input[ii_usize..ii_usize + t]);
                }
                ii += t as isize;
            }
        }

        // ===== Extend match length =====
        // Replicates C's LZO_OPT_UNALIGNED64 path: 8-byte comparisons with
        // intentional overshoot past ip_end (within the 20-byte safety margin).
        let mut m_len = 4usize;
        {
            // First 8-byte comparison at m_len=4
            if ip + m_len + 8 <= input.len() && m_pos + m_len + 8 <= input.len() {
                let v = get_le64(input, ip + m_len) ^ get_le64(input, m_pos + m_len);
                if v == 0 {
                    loop {
                        m_len += 8;
                        if ip + m_len + 8 > input.len() || m_pos + m_len + 8 > input.len() {
                            // Near end of buffer — check ip_end and stop
                            if ip + m_len >= ip_end {
                                break;
                            }
                            // Fall back to byte-by-byte for the remainder
                            while ip + m_len < ip_end
                                && ip + m_len < input.len()
                                && m_pos + m_len < input.len()
                                && input[ip + m_len] == input[m_pos + m_len]
                            {
                                m_len += 1;
                            }
                            break;
                        }
                        let v = get_le64(input, ip + m_len) ^ get_le64(input, m_pos + m_len);
                        if ip + m_len >= ip_end {
                            break; // m_len_done (intentional overshoot)
                        }
                        if v != 0 {
                            m_len += (v.trailing_zeros() / 8) as usize;
                            break;
                        }
                    }
                } else {
                    m_len += (v.trailing_zeros() / 8) as usize;
                }
            } else {
                // Not enough room for 8-byte comparison — byte-by-byte
                while ip + m_len < ip_end
                    && ip + m_len < input.len()
                    && m_pos + m_len < input.len()
                    && input[ip + m_len] == input[m_pos + m_len]
                {
                    m_len += 1;
                }
            }
        }

        // ===== Encode the match =====
        ip += m_len;
        ii = ip as isize;

        if m_len <= M2_MAX_LEN && m_off <= M2_MAX_OFFSET {
            let mo = m_off - 1;
            out.push((((m_len - 1) << 5) | ((mo & 7) << 2)) as u8);
            out.push((mo >> 3) as u8);
        } else if m_off <= M3_MAX_OFFSET {
            let mo = m_off - 1;
            if m_len <= M3_MAX_LEN {
                out.push(M3_MARKER | (m_len - 2) as u8);
            } else {
                let mut ml = m_len - M3_MAX_LEN;
                out.push(M3_MARKER);
                while ml > 255 {
                    ml -= 255;
                    out.push(0);
                }
                out.push(ml as u8);
            }
            out.push((mo << 2) as u8);
            out.push((mo >> 6) as u8);
        } else {
            let mo = m_off - 0x4000;
            if m_len <= M4_MAX_LEN {
                out.push(M4_MARKER | (((mo >> 11) & 8) as u8) | (m_len - 2) as u8);
            } else {
                let mut ml = m_len - M4_MAX_LEN;
                out.push(M4_MARKER | (((mo >> 11) & 8) as u8));
                while ml > 255 {
                    ml -= 255;
                    out.push(0);
                }
                out.push(ml as u8);
            }
            out.push((mo << 2) as u8);
            out.push((mo >> 6) as u8);
        }
    }

    // Return: trailing literals = chunk_end - ii + ti (matching C's pd(in_end, ii-ti))
    let consumed = (chunk_end as isize - ii + ti as isize) as usize;
    (consumed, out.len() - out_start)
}

/// Public entry point: lzo1x_1_compress
pub fn compress(input: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(input.len() + input.len() / 16 + 64 + 3);
    let mut dict = vec![0u16; D_SIZE];

    let in_len = input.len();
    if in_len == 0 {
        out.push(M4_MARKER | 1);
        out.push(0);
        out.push(0);
        return out;
    }

    let mut ip = 0usize;
    let mut l = in_len;
    let mut t = 0usize;

    while l > 20 {
        let ll = l.min(49152);
        dict.fill(0);

        let (consumed, _) = do_compress(input, ip, ll, &mut out, t, &mut dict);
        ip += ll;
        l -= ll;
        t = consumed;
    }
    t += l;

    // Encode remaining literals
    if t > 0 {
        let ii = in_len - t;
        if out.is_empty() && t <= 238 {
            out.push((17 + t) as u8);
        } else if t <= 3 {
            let idx = out.len() - 2;
            out[idx] |= t as u8;
        } else if t <= 18 {
            out.push((t - 3) as u8);
        } else {
            let mut tt = t - 18;
            out.push(0);
            while tt > 255 {
                tt -= 255;
                out.push(0);
            }
            out.push(tt as u8);
        }
        out.extend_from_slice(&input[ii..ii + t]);
    }

    // EOF marker
    out.push(M4_MARKER | 1);
    out.push(0);
    out.push(0);

    out
}
