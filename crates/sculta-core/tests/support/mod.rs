//! Helpers shared by integration tests.

/// Minimal RFC 1951 fixed-Huffman + PNG Sub-filter RGB decoder matching `sculta_core::render`.
pub fn decode_png_rgb(png: &[u8]) -> (u32, u32, Vec<u8>) {
    let (width, height, channels, rgb) = decode_png(png);
    assert_eq!(channels, 3, "expected truecolor RGB");
    (width, height, rgb)
}

/// Width, height, channels per pixel (3, or 4 with alpha) and the samples.
pub fn decode_png(png: &[u8]) -> (u32, u32, usize, Vec<u8>) {
    assert!(png.len() > 33, "PNG too short");
    assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10], "invalid PNG signature");

    let mut pos = 8usize;
    let mut width = 0u32;
    let mut height = 0u32;
    let mut channels = 0usize;
    let mut idat = Vec::new();
    let mut saw_iend = false;

    while pos + 12 <= png.len() {
        let len = u32::from_be_bytes(png[pos..pos + 4].try_into().expect("4-byte chunk len")) as usize;
        let tag = &png[pos + 4..pos + 8];
        let data = &png[pos + 8..pos + 8 + len];
        pos += 12 + len;
        match tag {
            b"IHDR" => {
                assert_eq!(len, 13);
                width = u32::from_be_bytes(data[0..4].try_into().expect("4-byte width"));
                height = u32::from_be_bytes(data[4..8].try_into().expect("4-byte height"));
                assert_eq!(data[8], 8, "expected 8-bit depth");
                channels = match data[9] {
                    2 => 3,
                    6 => 4,
                    other => panic!("expected truecolor, got color type {other}"),
                };
            }
            b"IDAT" => idat.extend_from_slice(data),
            b"IEND" => {
                saw_iend = true;
                break;
            }
            _ => {}
        }
    }
    assert!(saw_iend, "missing IEND chunk");
    assert!(width > 0 && height > 0, "invalid PNG dimensions");
    assert!(idat.len() >= 6, "IDAT zlib stream too short");
    assert_eq!(idat[0], 0x78);

    // Bit reader over deflate payload (skip 2-byte zlib header, leave 4-byte adler32)
    struct BitReader<'a> {
        data: &'a [u8],
        bit_pos: usize,
    }
    impl<'a> BitReader<'a> {
        fn read_bit(&mut self) -> u32 {
            let byte = self.data[self.bit_pos / 8];
            let bit = (byte >> (self.bit_pos % 8)) & 1;
            self.bit_pos += 1;
            bit as u32
        }
        fn read_bits_lsb(&mut self, n: u8) -> u32 {
            let mut v = 0u32;
            for i in 0..n {
                v |= self.read_bit() << i;
            }
            v
        }
        fn read_bits_msb(&mut self, n: u8) -> u32 {
            let mut v = 0u32;
            for _ in 0..n {
                v = (v << 1) | self.read_bit();
            }
            v
        }
        fn read_fixed_lit(&mut self) -> u16 {
            let c7 = self.read_bits_msb(7);
            if c7 <= 0b001_0111 {
                return (256 + c7) as u16;
            }
            let c8 = (c7 << 1) | self.read_bit();
            if (0x30..=0xBF).contains(&c8) {
                return (c8 - 0x30) as u16;
            }
            if (0xC0..=0xC7).contains(&c8) {
                return (280 + (c8 - 0xC0)) as u16;
            }
            let c9 = (c8 << 1) | self.read_bit();
            assert!((0x190..=0x1FF).contains(&c9), "invalid fixed Huffman code {c9:#x}");
            (144 + (c9 - 0x190)) as u16
        }
    }

    const LEN_BASE: [usize; 29] = [
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99,
        115, 131, 163, 195, 227, 258,
    ];
    const LEN_EXTRA: [u8; 29] = [
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
    ];
    const DIST_BASE: [usize; 30] = [
        1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025,
        1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
    ];
    const DIST_EXTRA: [u8; 30] = [
        0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12,
        12, 13, 13,
    ];

    let mut br = BitReader {
        data: &idat[2..idat.len() - 4],
        bit_pos: 0,
    };
    let mut raw = Vec::with_capacity((height as usize) * (1 + width as usize * channels));
    loop {
        let bfinal = br.read_bit();
        let btype = br.read_bits_lsb(2);
        assert_eq!(btype, 1, "expected fixed Huffman deflate block");
        loop {
            let sym = br.read_fixed_lit();
            if sym < 256 {
                raw.push(sym as u8);
            } else if sym == 256 {
                break;
            } else {
                let li = (sym - 257) as usize;
                let length = LEN_BASE[li] + br.read_bits_lsb(LEN_EXTRA[li]) as usize;
                let di = br.read_bits_msb(5) as usize;
                let dist = DIST_BASE[di] + br.read_bits_lsb(DIST_EXTRA[di]) as usize;
                for _ in 0..length {
                    let b = raw[raw.len() - dist];
                    raw.push(b);
                }
            }
        }
        if bfinal == 1 {
            break;
        }
    }

    let row_bytes = width as usize * channels;
    let stride = 1 + row_bytes;
    assert_eq!(raw.len(), height as usize * stride, "unexpected decoded scanline byte count");

    let mut rgb = vec![0u8; height as usize * row_bytes];
    for y in 0..height as usize {
        let filter = raw[y * stride];
        let src = &raw[y * stride + 1..y * stride + stride];
        let dst = &mut rgb[y * row_bytes..(y + 1) * row_bytes];
        match filter {
            0 => dst.copy_from_slice(src),
            1 => {
                for x in 0..row_bytes {
                    let left = if x >= channels { dst[x - channels] } else { 0 };
                    dst[x] = src[x].wrapping_add(left);
                }
            }
            other => panic!("unexpected PNG filter type {other}"),
        }
    }
    (width, height, channels, rgb)
}
