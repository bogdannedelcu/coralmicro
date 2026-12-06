extern "C" void sentai_quant_uint8_to_int8(uint8_t* buf, int count, int zp) {
  if (zp == -128) {
    uint32_t* p32 = reinterpret_cast<uint32_t*>(buf);
    int n32 = count / 4;
    constexpr int kPre = 64;  // prefetch 256 bytes ahead
    // Bound the 8x unrolled loop to whole groups of 8 words.  With the
    // former bound (i < n32) a word count that is not a multiple of 8
    // made the last pass write up to 28 bytes past the buffer, and the
    // byte tail below then XORed the last partial group a second time,
    // leaving it unconverted.  Latent for the tensor sizes in use
    // (921600, 460800: multiples of 32).  The byte tail starts at
    // n32_blk * 4, exactly where this loop stops.
    const int n32_blk = n32 & ~7;
    for (int i = 0; i < n32_blk; i += 8) {
      if (i + kPre < n32)
        __builtin_prefetch(&p32[i + kPre], 1, 0);
      p32[i]   ^= 0x80808080u;
      p32[i+1] ^= 0x80808080u;
      p32[i+2] ^= 0x80808080u;
      p32[i+3] ^= 0x80808080u;
      p32[i+4] ^= 0x80808080u;
      p32[i+5] ^= 0x80808080u;
      p32[i+6] ^= 0x80808080u;
      p32[i+7] ^= 0x80808080u;
    }
    for (int i = n32_blk * 4; i < count; i++)
      reinterpret_cast<int8_t*>(buf)[i] =
          static_cast<int8_t>(buf[i] ^ 0x80u);
  } else {
    int8_t* dst = reinterpret_cast<int8_t*>(buf);
    for (int i = 0; i < count; i++) {
      int v = static_cast<int>(buf[i]) + zp;
      if (v < -128) v = -128;
      if (v >  127) v =  127;
      dst[i] = static_cast<int8_t>(v);
    }
  }
}

