//! Pure Rust port of the LZO1X-999 compressor (`lzo1x_999_compress`).
//!
//! Ported from LZO 2.10 `src/lzo1x_9x.c` + `src/lzo_swd.ch` + `src/lzo_mchw.ch`.
//! Byte-identical to the C reference build on x86-64 little-endian, where:
//! - `lzo_uint` / `lzo_xint` are 64-bit (Win64 LLP64), so the HEAD3 `DMUL`
//!   multiply is done in u64,
//! - `swd_uint` is u16 (`SWD_N + 2*SWD_F < 65535`), `SWD_UINT_MAX` = 0xffff,
//! - `LZO_OPT_UNALIGNED16` = 1, so HEAD2 is a native little-endian u16 load,
//! - HEAD2 code is active: `IF_HEAD2(s)` expands to nothing, turning
//!   `IF_HEAD2(s) { ... }` into an unconditional block.
//!
//! `lzo1x_999_compress` is `lzo1x_999_compress_level(..., 8)`, i.e. table
//! entry `{ try_lazy=2, good_length=32, max_lazy=128, nice_length=SWD_F,
//! max_chain=2048, flags=1 }` — but `nice_length` is passed as 0 (see the
//! `#if 0` in `lzo1x_999_compress_level`), so `swd->nice_length` keeps its
//! `swd_init` default of `SWD_F` (2048). `flags & 1` enables `use_best_off`.
//!
//! GPL-2.0-or-later (same as upstream LZO).

// Constants from config1x.h
const M1_MAX_OFFSET: usize = 0x0400;
const M2_MAX_OFFSET: usize = 0x0800;
const M3_MAX_OFFSET: usize = 0x4000;
const M4_MAX_OFFSET: usize = 0xbfff;
const MX_MAX_OFFSET: usize = M1_MAX_OFFSET + M2_MAX_OFFSET;

const M2_MIN_LEN: usize = 3;
const M2_MAX_LEN: usize = 8;
const M3_MAX_LEN: usize = 33;
const M4_MAX_LEN: usize = 9;

const M1_MARKER: u8 = 0;
const M3_MARKER: u8 = 32;
const M4_MARKER: u8 = 16;

// Sliding window dictionary constants (lzo1x_9x.c + lzo_swd.ch)
const SWD_N: usize = M4_MAX_OFFSET; // size of ring buffer (49151)
const SWD_F: usize = 2048; // upper limit for match length
const SWD_THRESHOLD: usize = 1; // lower limit for match length
const SWD_HSIZE: usize = 16384;
const SWD_MAX_CHAIN: usize = 2048;
const SWD_BEST_OFF: usize = 34; // max(M2_MAX_LEN, M3_MAX_LEN, M4_MAX_LEN) + 1
const B_SIZE: usize = SWD_N + SWD_F; // 51199 — ring size (s->b_size)
const B_LEN: usize = SWD_N + SWD_F + SWD_F; // 53247 — allocation incl. wrap mirror
const NIL2: u16 = 0xffff; // SWD_UINT_MAX

/// HEAD3(b,p) = ((DMUL(0x9f5f, ((((b[p]<<5)^b[p+1])<<5)^b[p+2]))) >> 5) & (SWD_HSIZE-1)
/// DMUL(a,b) = (lzo_xint)(a * b) with lzo_xint = u64 — the product reaches
/// ~2^33, so the multiply must be 64-bit to match the C reference.
#[inline(always)]
fn head3(b: &[u8], p: usize) -> usize {
    let x = ((((b[p] as u64) << 5) ^ (b[p + 1] as u64)) << 5) ^ (b[p + 2] as u64);
    ((0x9f5fu64.wrapping_mul(x) >> 5) & (SWD_HSIZE - 1) as u64) as usize
}

/// HEAD2(b,p) = UA_GET_NE16(b+p) — native little-endian 16-bit load.
#[inline(always)]
fn head2(b: &[u8], p: usize) -> usize {
    u16::from_le_bytes([b[p], b[p + 1]]) as usize
}

/// Combined `LZO_COMPRESS_T` (lzo_mchw.ch) + `lzo_swd_t` (lzo_swd.ch) state.
/// Field names mirror the C struct members they replace.
struct State<'a> {
    input: &'a [u8],

    // --- LZO_COMPRESS_T ---
    ip: usize,    // c->ip: input position of the next byte getbyte() reads
    look: usize,  // c->look
    m_len: usize, // c->m_len
    m_off: usize, // c->m_off
    bp: usize,    // c->bp: input position of the current match start
    r1_lit: usize,
    r1_m_len: usize,

    // --- lzo_swd_t ---
    s_look: usize,  // s->look: valid bytes at s_bp in the ring
    s_m_len: usize, // s->m_len
    s_m_off: usize, // s->m_off
    s_m_pos: usize, // s->m_pos (ring position of the best match)
    b_char: i32,    // s->b_char (-1 once the input is exhausted)
    max_chain: usize,
    nice_length: usize,
    use_best_off: bool,
    best_off: [usize; SWD_BEST_OFF],
    best_pos: [usize; SWD_BEST_OFF],
    s_ip: usize, // s->ip: ring write position
    s_bp: usize, // s->bp: ring current position
    s_rp: usize, // s->rp: ring remove position
    node_count: usize,
    first_rp: usize,
    b: Vec<u8>,          // s->b[SWD_N + SWD_F + SWD_F]; b[B_SIZE..] mirrors b[0..SWD_F]
    head3: Vec<u16>,     // s->head3[SWD_HSIZE]
    succ3: Vec<u16>,     // s->succ3[SWD_N + SWD_F]
    best3: Vec<u16>,     // s->best3[SWD_N + SWD_F]
    llen3: Vec<u16>,     // s->llen3[SWD_HSIZE]
    head2: Vec<u16>,     // s->head2[65536]
}

impl<'a> State<'a> {
    fn new(input: &'a [u8]) -> Self {
        State {
            input,
            ip: 0,
            look: 0,
            m_len: 0,
            m_off: 0,
            bp: 0,
            r1_lit: 0,
            r1_m_len: 0,
            s_look: 0,
            s_m_len: 0,
            s_m_off: 0,
            s_m_pos: 0,
            b_char: 0,
            max_chain: SWD_MAX_CHAIN,
            nice_length: SWD_F,
            use_best_off: false,
            best_off: [0; SWD_BEST_OFF],
            best_pos: [0; SWD_BEST_OFF],
            s_ip: 0,
            s_bp: 0,
            s_rp: 0,
            node_count: SWD_N,
            first_rp: 0,
            b: vec![0u8; B_LEN],
            head3: vec![0u16; SWD_HSIZE],
            succ3: vec![0u16; SWD_N + SWD_F],
            best3: vec![0u16; SWD_N + SWD_F],
            llen3: vec![0u16; SWD_HSIZE],
            head2: vec![NIL2; 65536],
        }
    }

    /// s_get_head3(s,key): head3[key], or SWD_UINT_MAX if the list is empty.
    #[inline(always)]
    fn get_head3(&self, key: usize) -> u16 {
        if self.llen3[key] == 0 {
            NIL2
        } else {
            self.head3[key]
        }
    }

    /// swd_pos2off(s,pos): distance back from s_bp to ring position `pos`.
    #[inline(always)]
    fn pos2off(&self, pos: usize) -> usize {
        if self.s_bp > pos {
            self.s_bp - pos
        } else {
            B_SIZE - (pos - self.s_bp)
        }
    }

    /// swd_init(s, dict=NULL, dict_len=0)
    fn swd_init(&mut self) {
        self.s_m_len = 0;
        self.s_m_off = 0;
        self.best_off = [0; SWD_BEST_OFF];
        self.best_pos = [0; SWD_BEST_OFF];
        self.max_chain = SWD_MAX_CHAIN;
        self.nice_length = SWD_F;
        self.use_best_off = false;
        self.node_count = SWD_N;
        self.llen3.fill(0);
        self.head2.fill(NIL2);
        self.s_ip = 0;
        // swd_initdict: no dictionary, returns immediately.
        self.s_bp = self.s_ip;
        self.first_rp = self.s_ip;

        self.s_look = self.input.len() - self.ip; // c->in_end - c->ip (c->ip == 0 here)
        if self.s_look > 0 {
            if self.s_look > SWD_F {
                self.s_look = SWD_F;
            }
            let n = self.s_look;
            self.b[self.s_ip..self.s_ip + n]
                .copy_from_slice(&self.input[self.ip..self.ip + n]);
            self.ip += n;
            self.s_ip += n;
        }
        if self.s_ip == B_SIZE {
            self.s_ip = 0;
        }
        // look >= 2 && dict_len > 0 -> swd_insertdict: skipped (no dictionary).

        self.s_rp = self.first_rp;
        if self.s_rp >= self.node_count {
            self.s_rp -= self.node_count;
        } else {
            self.s_rp += B_SIZE - self.node_count;
        }

        // Initialize memory for the first few HEAD3 (value doesn't matter).
        if self.s_look < 3 {
            let p = self.s_bp + self.s_look;
            self.b[p] = 0;
            self.b[p + 1] = 0;
            self.b[p + 2] = 0;
        }
    }

    /// swd_getbyte(s): append one input byte at s_ip, advance s_ip/s_bp/s_rp.
    fn swd_getbyte(&mut self) {
        let byte = if self.ip < self.input.len() {
            let v = self.input[self.ip];
            self.ip += 1;
            Some(v)
        } else {
            None
        };
        match byte {
            None => {
                if self.s_look > 0 {
                    self.s_look -= 1;
                }
                self.b[self.s_ip] = 0;
                if self.s_ip < SWD_F {
                    self.b[B_SIZE + self.s_ip] = 0; // b_wrap[s->ip]
                }
            }
            Some(v) => {
                self.b[self.s_ip] = v;
                if self.s_ip < SWD_F {
                    self.b[B_SIZE + self.s_ip] = v; // b_wrap[s->ip]
                }
            }
        }
        self.s_ip += 1;
        if self.s_ip == B_SIZE {
            self.s_ip = 0;
        }
        self.s_bp += 1;
        if self.s_bp == B_SIZE {
            self.s_bp = 0;
        }
        self.s_rp += 1;
        if self.s_rp == B_SIZE {
            self.s_rp = 0;
        }
    }

    /// swd_remove_node(s,node)
    fn swd_remove_node(&mut self, node: usize) {
        if self.node_count == 0 {
            let key = head3(&self.b, node);
            self.llen3[key] = self.llen3[key].wrapping_sub(1);
            // HEAD2 block (unconditional: IF_HEAD2 expands to nothing)
            let key2 = head2(&self.b, node);
            if self.head2[key2] as usize == node {
                self.head2[key2] = NIL2;
            }
        } else {
            self.node_count -= 1;
        }
    }

    /// swd_accept(s,n): accept n bytes — remove rp, insert bp, advance.
    fn swd_accept(&mut self, n: usize) {
        let mut n = n;
        while n > 0 {
            n -= 1;
            self.swd_remove_node(self.s_rp);

            // add bp into HEAD3
            let key = head3(&self.b, self.s_bp);
            let h = self.get_head3(key);
            self.succ3[self.s_bp] = h;
            self.head3[key] = self.s_bp as u16;
            self.best3[self.s_bp] = (SWD_F + 1) as u16;
            self.llen3[key] = self.llen3[key].wrapping_add(1);

            // add bp into HEAD2 (unconditional)
            let key2 = head2(&self.b, self.s_bp);
            self.head2[key2] = self.s_bp as u16;

            self.swd_getbyte();
        }
    }

    /// swd_search(s,node,cnt): walk the HEAD3 chain starting at `node`.
    fn swd_search(&mut self, node: usize, cnt: usize) {
        let mut m_len = self.s_m_len;
        let bp = self.s_bp;
        let look = self.s_look;
        let bx = bp + look; // px = b + bp + look (exclusive end)
        let mut node = node;
        let mut cnt = cnt;
        let mut scan_end1 = self.b[bp + m_len - 1];

        // C: for ( ; cnt-- > 0; node = succ3[node])
        while cnt > 0 {
            cnt -= 1;
            if self.b[node + m_len - 1] == scan_end1
                && self.b[node + m_len] == self.b[bp + m_len]
                && self.b[node] == self.b[bp]
                && self.b[node + 1] == self.b[bp + 1]
            {
                // p1 = bp+2, p2 = b+node+2;
                // do {} while (++p1 < px && *p1 == *++p2);
                let mut p1 = bp + 2;
                let mut p2 = node + 2;
                loop {
                    p1 += 1;
                    if p1 >= bx {
                        break;
                    }
                    p2 += 1;
                    if self.b[p1] != self.b[p2] {
                        break;
                    }
                }
                let i = p1 - bp;

                if i < SWD_BEST_OFF && self.best_pos[i] == 0 {
                    self.best_pos[i] = node + 1;
                }
                if i > m_len {
                    self.s_m_len = i;
                    m_len = i;
                    self.s_m_pos = node;
                    if m_len == look {
                        return;
                    }
                    if m_len >= self.nice_length {
                        return;
                    }
                    if m_len > self.best3[node] as usize {
                        return;
                    }
                    scan_end1 = self.b[bp + m_len - 1];
                }
            }
            node = self.succ3[node] as usize;
        }
    }

    /// swd_search2(s): HEAD2 lookup (HEAD2 is defined and active).
    fn swd_search2(&mut self) -> bool {
        let key = head2(&self.b, self.s_bp);
        let k = self.head2[key] as usize;
        if k == NIL2 as usize {
            return false;
        }
        if self.best_pos[2] == 0 {
            self.best_pos[2] = k + 1;
        }
        if self.s_m_len < 2 {
            self.s_m_len = 2;
            self.s_m_pos = k;
        }
        true
    }

    /// swd_findbest(s)
    fn swd_findbest(&mut self) {
        // get current head, add bp into HEAD3
        let key = head3(&self.b, self.s_bp);
        let h = self.get_head3(key);
        self.succ3[self.s_bp] = h;
        let node = h as usize;
        let cnt_old = self.llen3[key];
        self.llen3[key] = self.llen3[key].wrapping_add(1);
        let mut cnt = cnt_old as usize;
        if cnt > self.max_chain && self.max_chain > 0 {
            cnt = self.max_chain;
        }
        self.head3[key] = self.s_bp as u16;

        self.b_char = self.b[self.s_bp] as i32;
        let len = self.s_m_len;
        if self.s_m_len >= self.s_look {
            if self.s_look == 0 {
                self.b_char = -1;
            }
            self.s_m_off = 0;
            self.best3[self.s_bp] = (SWD_F + 1) as u16;
        } else {
            // HEAD2 is defined: swd_search2 gates the HEAD3 chain walk.
            if self.swd_search2() && self.s_look >= 3 {
                self.swd_search(node, cnt);
            }
            if self.s_m_len > len {
                let off = self.pos2off(self.s_m_pos);
                self.s_m_off = off;
            }
            self.best3[self.s_bp] = self.s_m_len as u16;

            if self.use_best_off {
                for i in 2..SWD_BEST_OFF {
                    let v = if self.best_pos[i] > 0 {
                        self.pos2off(self.best_pos[i] - 1)
                    } else {
                        0
                    };
                    self.best_off[i] = v;
                }
            }
        }

        self.swd_remove_node(self.s_rp);

        // add bp into HEAD2 (unconditional)
        let key2 = head2(&self.b, self.s_bp);
        self.head2[key2] = self.s_bp as u16;
    }

    /// find_match(c,s,this_len,skip) (lzo_mchw.ch)
    fn find_match(&mut self, this_len: usize, skip: usize) {
        if skip > 0 {
            debug_assert!(this_len >= skip);
            self.swd_accept(this_len - skip);
        } else {
            debug_assert!(this_len <= 1);
        }

        self.s_m_len = SWD_THRESHOLD;
        self.s_m_off = 0;
        if self.use_best_off {
            self.best_pos = [0; SWD_BEST_OFF];
        }
        self.swd_findbest();
        self.m_len = self.s_m_len;
        self.m_off = self.s_m_off;

        self.swd_getbyte();

        if self.b_char < 0 {
            self.look = 0;
            self.m_len = 0;
            // swd_exit: no-op (nothing heap-allocated by the SWD itself)
        } else {
            self.look = self.s_look + 1;
        }
        self.bp = self.ip - self.look;
    }
}

/// len_of_coded_match(m_len,m_off,lit) (lzo1x_9x.c)
fn len_of_coded_match(m_len: usize, m_off: usize, lit: usize) -> usize {
    let mut n = 4usize;
    if m_len < 2 {
        return 0;
    }
    if m_len == 2 {
        return if m_off <= M1_MAX_OFFSET && lit > 0 && lit < 4 {
            2
        } else {
            0
        };
    }
    if m_len <= M2_MAX_LEN && m_off <= M2_MAX_OFFSET {
        return 2;
    }
    if m_len == M2_MIN_LEN && m_off <= MX_MAX_OFFSET && lit >= 4 {
        return 2;
    }
    if m_off <= M3_MAX_OFFSET {
        if m_len <= M3_MAX_LEN {
            return 3;
        }
        let mut ml = m_len - M3_MAX_LEN;
        while ml > 255 {
            ml -= 255;
            n += 1;
        }
        return n;
    }
    if m_off <= M4_MAX_OFFSET {
        if m_len <= M4_MAX_LEN {
            return 3;
        }
        let mut ml = m_len - M4_MAX_LEN;
        while ml > 255 {
            ml -= 255;
            n += 1;
        }
        return n;
    }
    0
}

/// min_gain(ahead,lit1,lit2,l1,l2,l3) (lzo1x_9x.c).
/// C computes this in u64 with wraparound and clamps via a signed
/// reinterpretation; since all true values are tiny, signed i64 arithmetic
/// is exactly equivalent.
fn min_gain(ahead: usize, lit1: usize, lit2: usize, l1: usize, l2: usize, l3: usize) -> usize {
    let mut g = ahead as i64;
    if lit1 <= 3 {
        g += if lit2 <= 3 { 0 } else { 2 };
    } else if lit1 <= 18 {
        g += if lit2 <= 18 { 0 } else { 1 };
    }
    g += (l2 as i64 - l1 as i64) * 2;
    if l3 != 0 {
        g -= (ahead as i64 - l3 as i64) * 2;
    }
    if g < 0 {
        g = 0;
    }
    g as usize
}

/// better_match(swd,m_len,m_off) — SWD_BEST_OFF path, LZO1X variant.
fn better_match(best_off: &[usize; SWD_BEST_OFF], m_len: &mut usize, m_off: &mut usize) {
    if *m_len <= M2_MIN_LEN {
        return;
    }
    if *m_off <= M2_MAX_OFFSET {
        return;
    }

    // M3/M4 -> M2
    if *m_len >= M2_MIN_LEN + 1
        && *m_len <= M2_MAX_LEN + 1
        && best_off[*m_len - 1] != 0
        && best_off[*m_len - 1] <= M2_MAX_OFFSET
    {
        *m_len -= 1;
        *m_off = best_off[*m_len];
        return;
    }
    // M4 -> M2
    if *m_off > M3_MAX_OFFSET
        && *m_len >= M4_MAX_LEN + 1
        && *m_len <= M2_MAX_LEN + 2
        && best_off[*m_len - 2] != 0
        && best_off[*m_len - 2] <= M2_MAX_OFFSET
    {
        *m_len -= 2;
        *m_off = best_off[*m_len];
        return;
    }
    // M4 -> M3
    if *m_off > M3_MAX_OFFSET
        && *m_len >= M4_MAX_LEN + 1
        && *m_len <= M3_MAX_LEN + 1
        && best_off[*m_len - 1] != 0
        && best_off[*m_len - 1] <= M3_MAX_OFFSET
    {
        *m_len -= 1;
        *m_off = best_off[*m_len];
    }
}

/// STORE_RUN(c,op,ii,t) (lzo1x_9x.c, LZO1X path)
fn store_run(out: &mut Vec<u8>, input: &[u8], ii: usize, t: usize) {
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

/// code_run(c,op,ii,lit,m_len) (lzo1x_9x.c)
fn code_run(
    out: &mut Vec<u8>,
    input: &[u8],
    ii: usize,
    lit: usize,
    m_len: usize,
    r1_lit: &mut usize,
    r1_m_len: &mut usize,
) {
    if lit > 0 {
        store_run(out, input, ii, lit);
        *r1_m_len = m_len;
        *r1_lit = lit;
    } else {
        *r1_m_len = 0;
        *r1_lit = 0;
    }
}

/// code_match(c,op,m_len,m_off) (lzo1x_9x.c, LZO1X path)
fn code_match(out: &mut Vec<u8>, m_len: usize, m_off: usize, r1_lit: usize) {
    if m_len == 2 {
        // M1a: m_off <= M1_MAX_OFFSET, 0 < r1_lit < 4
        let mo = m_off - 1;
        out.push(M1_MARKER | (((mo & 3) << 2) as u8));
        out.push((mo >> 2) as u8);
    } else if m_len <= M2_MAX_LEN && m_off <= M2_MAX_OFFSET {
        // M2
        let mo = m_off - 1;
        out.push((((m_len - 1) << 5) | ((mo & 7) << 2)) as u8);
        out.push((mo >> 3) as u8);
    } else if m_len == M2_MIN_LEN && m_off <= MX_MAX_OFFSET && r1_lit >= 4 {
        // M1b: m_len == 3, M2_MAX_OFFSET < m_off <= MX_MAX_OFFSET, r1_lit >= 4
        let mo = m_off - 1 - M2_MAX_OFFSET;
        out.push(M1_MARKER | (((mo & 3) << 2) as u8));
        out.push((mo >> 2) as u8);
    } else if m_off <= M3_MAX_OFFSET {
        // M3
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
        // M4: 0x4000 < m_off <= 0xbfff
        let mo = m_off - 0x4000;
        let k = ((mo & 0x4000) >> 11) as u8;
        if m_len <= M4_MAX_LEN {
            out.push(M4_MARKER | k | (m_len - 2) as u8);
        } else {
            let mut ml = m_len - M4_MAX_LEN;
            out.push(M4_MARKER | k);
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

/// Public entry point: `lzo1x_999_compress` (compression level 8).
pub fn compress_999(input: &[u8]) -> Vec<u8> {
    // Level 8 table entry { 2, 32, 128, SWD_F, 2048, 1 } with nice_length
    // forced to 0 by lzo1x_999_compress_level, so swd->nice_length stays SWD_F.
    const TRY_LAZY: usize = 2;
    const GOOD_LENGTH: usize = 32;
    const MAX_LAZY: usize = 128;
    const MAX_CHAIN: usize = 2048;

    let mut out: Vec<u8> = Vec::with_capacity(input.len() + input.len() / 16 + 64 + 3);
    let mut st = State::new(input);

    // init_match: swd_init + use_best_off = (flags & 1)
    st.swd_init();
    st.use_best_off = true;
    st.max_chain = MAX_CHAIN;

    let mut ii = 0usize; // input position of the pending literal run
    let mut lit = 0usize; // pending literal count

    st.find_match(0, 0);

    while st.look > 0 {
        let mut m_len = st.m_len;
        let mut m_off = st.m_off;

        if lit == 0 {
            ii = st.bp;
        }

        if m_len < 2
            || (m_len == 2 && (m_off > M1_MAX_OFFSET || lit == 0 || lit >= 4))
            || (m_len == 2 && out.is_empty())
            || (out.is_empty() && lit == 0)
        {
            // a literal
            m_len = 0;
        } else if m_len == M2_MIN_LEN && m_off > MX_MAX_OFFSET && lit >= 4 {
            // compression ratio improves if we code a literal in some cases
            m_len = 0;
        }

        if m_len == 0 {
            // a literal
            lit += 1;
            st.max_chain = MAX_CHAIN;
            st.find_match(1, 0);
            continue;
        }

        // a match
        if st.use_best_off {
            better_match(&st.best_off, &mut m_len, &mut m_off);
        }

        // shall we try a lazy match?
        let mut ahead = 0usize;
        let l1: usize;
        let max_ahead: usize;
        if TRY_LAZY == 0 || m_len >= MAX_LAZY {
            // no
            l1 = 0;
            max_ahead = 0;
        } else {
            // yes, try a lazy match
            l1 = len_of_coded_match(m_len, m_off, lit);
            debug_assert!(l1 > 0);
            max_ahead = TRY_LAZY.min(l1.wrapping_sub(1));
        }

        let mut lazy_taken = false;
        while ahead < max_ahead && st.look > m_len {
            if m_len >= GOOD_LENGTH {
                st.max_chain = MAX_CHAIN >> 2;
            } else {
                st.max_chain = MAX_CHAIN;
            }
            st.find_match(1, 0);
            ahead += 1;

            if st.m_len < m_len {
                continue;
            }
            if st.m_len == m_len && st.m_off >= m_off {
                continue;
            }
            if st.use_best_off {
                better_match(&st.best_off, &mut st.m_len, &mut st.m_off);
            }
            let l2 = len_of_coded_match(st.m_len, st.m_off, lit + ahead);
            if l2 == 0 {
                continue;
            }
            // compressed-data compatibility [see C source]
            let l3 = if out.is_empty() {
                0
            } else {
                len_of_coded_match(ahead, m_off, lit)
            };
            let lazy_match_min_gain = min_gain(ahead, lit, lit + ahead, l1, l2, l3);
            if st.m_len >= m_len + lazy_match_min_gain {
                if l3 != 0 {
                    // code previous run
                    code_run(
                        &mut out,
                        input,
                        ii,
                        lit,
                        ahead,
                        &mut st.r1_lit,
                        &mut st.r1_m_len,
                    );
                    lit = 0;
                    // code shortened match
                    code_match(&mut out, ahead, m_off, st.r1_lit);
                } else {
                    lit += ahead;
                }
                lazy_taken = true;
                break; // goto lazy_match_done
            }
        }

        if !lazy_taken {
            // 1 - code run
            code_run(
                &mut out,
                input,
                ii,
                lit,
                m_len,
                &mut st.r1_lit,
                &mut st.r1_m_len,
            );
            lit = 0;
            // 2 - code match
            code_match(&mut out, m_len, m_off, st.r1_lit);
            st.max_chain = MAX_CHAIN;
            st.find_match(m_len, 1 + ahead);
        }
        // lazy_match_done:
    }

    // store final run
    if lit > 0 {
        store_run(&mut out, input, ii, lit);
    }

    // LZO_EOF_CODE
    out.push(M4_MARKER | 1);
    out.push(0);
    out.push(0);

    out
}
