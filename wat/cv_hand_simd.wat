;; ============================================================================
;; Hand-Written WebAssembly Text (WAT) SIMD128 Computer Vision Kernel
;; Compiled with WABT: wat2wasm --enable-simd cv_hand_simd.wat -o cv_hand_simd.wasm
;;
;; Implements the complete Line-us real-time CV pipeline with zero runtime,
;; zero heap allocations, zero bounds-check branches, and hand-scheduled v128:
;;   1. build_homography_lut + remap_lut_fast (branchless 4x-unrolled word gather)
;;   2. classify_ink_simd (16px/iter fused RGBA->chroma/val + sampled ink color refs + traj mask
;;                         + arm freeze + persistence)
;;   3. erode_3x3_simd / dilate_3x3_simd (16px/iter separable v128.and / v128.or)
;;   4. build_fields_simd:
;;        - denoise opening (SIMD128)
;;        - workload 0 (Ricochet), 1 (Erosion & Memory), 2 (Gravity Wells CC)
;;        - u16 3-4 Chamfer Distance Transform (half bandwidth, SIMD init + fast sweep)
;;        - SIMD128 f32x4 8px/iter Surface Normal Field (NORM_X, NORM_Y)
;;        - SIMD128 4px/iter branchless RGBA debug visualization
;; ============================================================================

(module
  ;; 215 pages = 14,090,240 bytes (~13.8 MB static zero-alloc layout)
  (memory (export "memory") 215)

  ;; Sentinel white pixel (0xFFFFFFFF) at byte offset 0x12C000 (end of 640x480 CAM_RGBA)
  ;; Allows branchless OOB gather in remap_lut_fast!
  (data (i32.const 0x12C000) "\ff\ff\ff\ff")

  ;; --- Exported static pointer accessors (64KB-aligned) ---
  (func (export "ptr_cam_rgba")      (result i32) (i32.const 0x000000))
  (func (export "ptr_warp_rgba")     (result i32) (i32.const 0x130000))
  (func (export "ptr_traj_mask")     (result i32) (i32.const 0x290000))
  (func (export "ptr_arm_mask")      (result i32) (i32.const 0x2F0000))
  (func (export "ptr_hardened_mask") (result i32) (i32.const 0x350000))
  (func (export "ptr_obstacle_grid") (result i32) (i32.const 0x410000))
  (func (export "ptr_dist_u16")      (result i32) (i32.const 0x590000))
  (func (export "ptr_norm_x")        (result i32) (i32.const 0x640000))
  (func (export "ptr_norm_y")        (result i32) (i32.const 0x7A0000))
  (func (export "ptr_vis_rgba")      (result i32) (i32.const 0x900000))
  (func (export "ptr_lut_offsets")   (result i32) (i32.const 0xA60000))
  (func (export "ptr_wells_out")     (result i32) (i32.const 0xD20000))

  ;; Internal buffer addresses:
  ;;   PERSIST_BUF = 0x3B0000
  ;;   TMP_A       = 0x470000
  ;;   TMP_B       = 0x4D0000
  ;;   SCRATCH     = 0x530000
  ;;   DIST_U16    = 0x590000
  ;;   LUT_OFFSETS = 0xA60000
  ;;   CC_STACK    = 0xBC0000

  ;; --------------------------------------------------------------------------
  ;; reset_persistence(n: i32) — bulk memory.fill zeroing
  ;; --------------------------------------------------------------------------
  (func (export "reset_persistence") (param $n i32)
    (memory.fill (i32.const 0x3B0000) (i32.const 0) (local.get $n))
  )

  ;; --------------------------------------------------------------------------
  ;; build_homography_lut(src_w, src_h, dst_w, dst_h, h0..h8)
  ;; Precomputes exact byte offset into CAM_RGBA for each rectified paper pixel.
  ;; Out-of-bounds pixels point to sentinel 0x12C000 (white), making remap branchless!
  ;; --------------------------------------------------------------------------
  (func (export "build_homography_lut")
    (param $sw i32) (param $sh i32) (param $dw i32) (param $dh i32)
    (param $h0 f32) (param $h1 f32) (param $h2 f32)
    (param $h3 f32) (param $h4 f32) (param $h5 f32)
    (param $h6 f32) (param $h7 f32) (param $h8 f32)
    (local $y i32) (local $x i32)
    (local $yf f32) (local $xf f32)
    (local $rx f32) (local $ry f32) (local $rw f32)
    (local $inv f32) (local $sx f32) (local $sy f32)
    (local $ix i32) (local $iy i32)
    (local $lut_ptr i32)
    (local $max_sx f32) (local $max_sy f32)

    (local.set $max_sx (f32.convert_i32_u (i32.sub (local.get $sw) (i32.const 1))))
    (local.set $max_sy (f32.convert_i32_u (i32.sub (local.get $sh) (i32.const 1))))
    (local.set $lut_ptr (i32.const 0xA60000))

    (local.set $y (i32.const 0))
    (loop $yloop
      (local.set $yf (f32.convert_i32_u (local.get $y)))
      (local.set $rx (f32.add (f32.mul (local.get $h1) (local.get $yf)) (local.get $h2)))
      (local.set $ry (f32.add (f32.mul (local.get $h4) (local.get $yf)) (local.get $h5)))
      (local.set $rw (f32.add (f32.mul (local.get $h7) (local.get $yf)) (local.get $h8)))

      (local.set $x (i32.const 0))
      (loop $xloop
        (local.set $xf (f32.convert_i32_u (local.get $x)))
        (local.set $inv (f32.div (f32.const 1.0)
          (f32.add (f32.mul (local.get $h6) (local.get $xf)) (local.get $rw))))
        (local.set $sx (f32.mul (f32.add (f32.mul (local.get $h0) (local.get $xf)) (local.get $rx)) (local.get $inv)))
        (local.set $sy (f32.mul (f32.add (f32.mul (local.get $h3) (local.get $xf)) (local.get $ry)) (local.get $inv)))

        (if (i32.and
              (i32.and (f32.ge (local.get $sx) (f32.const 0.0)) (f32.ge (local.get $sy) (f32.const 0.0)))
              (i32.and (f32.le (local.get $sx) (local.get $max_sx)) (f32.le (local.get $sy) (local.get $max_sy))))
          (then
            (local.set $ix (i32.trunc_f32_u (f32.add (local.get $sx) (f32.const 0.5))))
            (local.set $iy (i32.trunc_f32_u (f32.add (local.get $sy) (f32.const 0.5))))
            (if (i32.ge_u (local.get $ix) (local.get $sw)) (then (local.set $ix (i32.sub (local.get $sw) (i32.const 1)))))
            (if (i32.ge_u (local.get $iy) (local.get $sh)) (then (local.set $iy (i32.sub (local.get $sh) (i32.const 1)))))
            ;; Store pre-shifted byte offset: (iy * sw + ix) << 2
            (i32.store (local.get $lut_ptr)
              (i32.shl (i32.add (i32.mul (local.get $iy) (local.get $sw)) (local.get $ix)) (i32.const 2)))
          )
          (else
            ;; Sentinel white pixel byte offset
            (i32.store (local.get $lut_ptr) (i32.const 0x12C000))
          )
        )

        (local.set $lut_ptr (i32.add (local.get $lut_ptr) (i32.const 4)))
        (local.set $x (i32.add (local.get $x) (i32.const 1)))
        (br_if $xloop (i32.lt_u (local.get $x) (local.get $dw)))
      )
      (local.set $y (i32.add (local.get $y) (i32.const 1)))
      (br_if $yloop (i32.lt_u (local.get $y) (local.get $dh)))
    )
  )

  ;; --------------------------------------------------------------------------
  ;; remap_lut_fast(dst_w, dst_h)
  ;; Branchless 4x-unrolled RGBA word gather using pre-shifted LUT byte offsets.
  ;; Zero branches per pixel, 16-byte SIMD store per 4 pixels!
  ;; --------------------------------------------------------------------------
  (func (export "remap_lut_fast") (param $dw i32) (param $dh i32)
    (local $end i32) (local $lp i32) (local $dp i32)
    (local $vidx v128) (local $vout v128)

    (local.set $lp (i32.const 0xA60000))
    (local.set $dp (i32.const 0x130000))
    (local.set $end (i32.add (i32.const 0xA60000) (i32.shl (i32.mul (local.get $dw) (local.get $dh)) (i32.const 2))))

    (loop $loop4
      (local.set $vidx (v128.load (local.get $lp)))
      (local.set $vout (i32x4.splat (i32.load (i32x4.extract_lane 0 (local.get $vidx)))))
      (local.set $vout (i32x4.replace_lane 1 (local.get $vout) (i32.load (i32x4.extract_lane 1 (local.get $vidx)))))
      (local.set $vout (i32x4.replace_lane 2 (local.get $vout) (i32.load (i32x4.extract_lane 2 (local.get $vidx)))))
      (local.set $vout (i32x4.replace_lane 3 (local.get $vout) (i32.load (i32x4.extract_lane 3 (local.get $vidx)))))
      (v128.store (local.get $dp) (local.get $vout))

      (local.set $lp (i32.add (local.get $lp) (i32.const 16)))
      (local.set $dp (i32.add (local.get $dp) (i32.const 16)))
      (br_if $loop4 (i32.lt_u (local.get $lp) (local.get $end)))
    )
  )

  ;; u8x16 |a - b|
  (func $absdiff (param $a v128) (param $b v128) (result v128)
    (i8x16.sub (i8x16.max_u (local.get $a) (local.get $b)) (i8x16.min_u (local.get $a) (local.get $b))))
  ;; u16x8 sum of the low / high 8 u8 lanes of three vectors
  (func $sum3_lo (param $a v128) (param $b v128) (param $c v128) (result v128)
    (i16x8.add (i16x8.add (i16x8.extend_low_i8x16_u (local.get $a)) (i16x8.extend_low_i8x16_u (local.get $b)))
               (i16x8.extend_low_i8x16_u (local.get $c))))
  (func $sum3_hi (param $a v128) (param $b v128) (param $c v128) (result v128)
    (i16x8.add (i16x8.add (i16x8.extend_high_i8x16_u (local.get $a)) (i16x8.extend_high_i8x16_u (local.get $b)))
               (i16x8.extend_high_i8x16_u (local.get $c))))

  ;; --------------------------------------------------------------------------
  ;; classify_ink_simd(w, h, cv_mode, sat_thresh, val_thresh, persist_frames, use_arm_mask,
;;                   use_ref, plotter_rgb, human_rgb, ref_tol)
  ;; Hand-scheduled 16-pixel-wide WASM SIMD128 fused classifier:
  ;;   - Deinterleaves 64 bytes (16 RGBA px) into R[16], G[16], B[16]
  ;;   - Exact integer chroma/saturation/value test without division
  ;;   - Optional sampled ink color references (0xRRGGBB): L1 RGB distance to plotter & human refs.
;;     Human = within ref_tol of human ref AND closer to it than the plotter ref (replaces generic
;;     chroma test); pixels within ref_tol of & closer to the plotter ref are never human.
;;   - Trajectory mask subtraction + overhead arm occlusion freeze + temporal persistence
  ;;   - Outputs binary mask (0 or 255) into TMP_A (0x470000)
  ;; --------------------------------------------------------------------------
  (func (export "classify_ink_simd")
    (param $w i32) (param $h i32) (param $cv_mode i32)
    (param $sat_thr i32) (param $val_thr i32) (param $pf i32) (param $use_arm i32)
    (param $use_ref i32) (param $p_rgb i32) (param $h_rgb i32) (param $ref_tol i32)

    (local $i i32) (local $n i32) (local $p i32)
    (local $q0 v128) (local $q1 v128) (local $q2 v128) (local $q3 v128)
    (local $vr v128) (local $vg v128) (local $vb v128)
    (local $vmax v128) (local $vmin v128) (local $vchroma v128)
    (local $vsat v128) (local $vink v128) (local $vcol v128)
    (local $vnot_traj v128) (local $vhuman v128)
    (local $varm v128) (local $vprev v128) (local $vnext v128)

    ;; Hoisted SIMD128 constants
    (local $c_val v128) (local $c_colval v128) (local $c_chr v128)
    (local $c_sat16 v128) (local $c_one v128) (local $c_pf v128)
    (local $c_pfm1 v128) (local $c_128 v128) (local $c_zero v128)
    (local $c_pr v128) (local $c_pg v128) (local $c_pb v128)
    (local $c_hr v128) (local $c_hg v128) (local $c_hb v128) (local $c_tol v128)
    (local $dp0 v128) (local $dp1 v128) (local $dh0 v128) (local $dh1 v128) (local $vplot v128)

    (if (i32.lt_u (local.get $pf) (i32.const 1)) (then (local.set $pf (i32.const 1))))
    (local.set $n (i32.mul (local.get $w) (local.get $h)))

    (local.set $c_val (i8x16.splat (local.get $val_thr)))
    (local.set $c_colval (i8x16.splat (i32.const 235)))
    (local.set $c_chr (i8x16.splat (i32.const 46)))
    (local.set $c_sat16 (i16x8.splat (local.get $sat_thr)))
    (local.set $c_one (i8x16.splat (i32.const 1)))
    (local.set $c_pf (i8x16.splat (local.get $pf)))
    (local.set $c_pfm1 (i8x16.splat (i32.sub (local.get $pf) (i32.const 1))))
    (local.set $c_128 (i8x16.splat (i32.const 128)))
    (local.set $c_zero (v128.const i32x4 0 0 0 0))
    (local.set $c_pr (i8x16.splat (i32.shr_u (local.get $p_rgb) (i32.const 16))))
    (local.set $c_pg (i8x16.splat (i32.shr_u (local.get $p_rgb) (i32.const 8))))
    (local.set $c_pb (i8x16.splat (local.get $p_rgb)))
    (local.set $c_hr (i8x16.splat (i32.shr_u (local.get $h_rgb) (i32.const 16))))
    (local.set $c_hg (i8x16.splat (i32.shr_u (local.get $h_rgb) (i32.const 8))))
    (local.set $c_hb (i8x16.splat (local.get $h_rgb)))
    (local.set $c_tol (i16x8.splat (local.get $ref_tol)))

    (local.set $i (i32.const 0))
    (local.set $p (i32.const 0x130000)) ;; WARP_RGBA

    (loop $loop16
      (local.set $q0 (v128.load (local.get $p)))
      (local.set $q1 (v128.load offset=16 (local.get $p)))
      (local.set $q2 (v128.load offset=32 (local.get $p)))
      (local.set $q3 (v128.load offset=48 (local.get $p)))

      ;; Deinterleave R[16], G[16], B[16]
      (local.set $vr
        (i8x16.shuffle 0 1 2 3 4 5 6 7 16 17 18 19 20 21 22 23
          (i8x16.shuffle 0 4 8 12 16 20 24 28 0 0 0 0 0 0 0 0 (local.get $q0) (local.get $q1))
          (i8x16.shuffle 0 4 8 12 16 20 24 28 0 0 0 0 0 0 0 0 (local.get $q2) (local.get $q3))))
      (local.set $vg
        (i8x16.shuffle 0 1 2 3 4 5 6 7 16 17 18 19 20 21 22 23
          (i8x16.shuffle 1 5 9 13 17 21 25 29 0 0 0 0 0 0 0 0 (local.get $q0) (local.get $q1))
          (i8x16.shuffle 1 5 9 13 17 21 25 29 0 0 0 0 0 0 0 0 (local.get $q2) (local.get $q3))))
      (local.set $vb
        (i8x16.shuffle 0 1 2 3 4 5 6 7 16 17 18 19 20 21 22 23
          (i8x16.shuffle 2 6 10 14 18 22 26 30 0 0 0 0 0 0 0 0 (local.get $q0) (local.get $q1))
          (i8x16.shuffle 2 6 10 14 18 22 26 30 0 0 0 0 0 0 0 0 (local.get $q2) (local.get $q3))))

      (local.set $vmax (i8x16.max_u (i8x16.max_u (local.get $vr) (local.get $vg)) (local.get $vb)))
      (local.set $vmin (i8x16.min_u (i8x16.min_u (local.get $vr) (local.get $vg)) (local.get $vb)))
      (local.set $vchroma (i8x16.sub (local.get $vmax) (local.get $vmin)))

      ;; Exact saturation: (chroma << 8) > (vmax * sat_thr) using u16x8 SIMD
      (local.set $vsat
        (i8x16.narrow_i16x8_s
          (i16x8.gt_u
            (i16x8.shl (i16x8.extend_low_i8x16_u (local.get $vchroma)) (i32.const 8))
            (i16x8.mul (i16x8.extend_low_i8x16_u (local.get $vmax)) (local.get $c_sat16)))
          (i16x8.gt_u
            (i16x8.shl (i16x8.extend_high_i8x16_u (local.get $vchroma)) (i32.const 8))
            (i16x8.mul (i16x8.extend_high_i8x16_u (local.get $vmax)) (local.get $c_sat16)))))

      (local.set $vink (v128.or (i8x16.lt_u (local.get $vmax) (local.get $c_val))
                                (i8x16.gt_u (local.get $vchroma) (local.get $c_chr))))
      ;; Colored human ink: passes exact integer saturation test (handles bright markers with channels up to 255)
      (local.set $vcol (v128.and (local.get $vsat) (i8x16.gt_u (local.get $vchroma) (local.get $c_chr))))
      (local.set $vplot (local.get $c_zero))

      ;; Sampled ink color references: u8 |a-b| summed into u16 L1 distances (lo/hi 8 lanes)
      (if (local.get $use_ref)
        (then
          (local.set $q0 (call $absdiff (local.get $vr) (local.get $c_pr)))
          (local.set $q1 (call $absdiff (local.get $vg) (local.get $c_pg)))
          (local.set $q2 (call $absdiff (local.get $vb) (local.get $c_pb)))
          (local.set $dp0 (call $sum3_lo (local.get $q0) (local.get $q1) (local.get $q2)))
          (local.set $dp1 (call $sum3_hi (local.get $q0) (local.get $q1) (local.get $q2)))
          (local.set $q0 (call $absdiff (local.get $vr) (local.get $c_hr)))
          (local.set $q1 (call $absdiff (local.get $vg) (local.get $c_hg)))
          (local.set $q2 (call $absdiff (local.get $vb) (local.get $c_hb)))
          (local.set $dh0 (call $sum3_lo (local.get $q0) (local.get $q1) (local.get $q2)))
          (local.set $dh1 (call $sum3_hi (local.get $q0) (local.get $q1) (local.get $q2)))
          ;; human-colored = dH <= tol && dH < dP ; plotter-colored = dP <= tol && dP < dH
          (local.set $vcol
            (i8x16.narrow_i16x8_s
              (v128.and (i16x8.le_u (local.get $dh0) (local.get $c_tol)) (i16x8.lt_u (local.get $dh0) (local.get $dp0)))
              (v128.and (i16x8.le_u (local.get $dh1) (local.get $c_tol)) (i16x8.lt_u (local.get $dh1) (local.get $dp1)))))
          (local.set $vplot
            (i8x16.narrow_i16x8_s
              (v128.and (i16x8.le_u (local.get $dp0) (local.get $c_tol)) (i16x8.lt_u (local.get $dp0) (local.get $dh0)))
              (v128.and (i16x8.le_u (local.get $dp1) (local.get $c_tol)) (i16x8.lt_u (local.get $dp1) (local.get $dh1)))))
          ;; Sampled human color always counts as ink (e.g. light/pastel markers above val_thresh)
          (local.set $vink (v128.or (local.get $vink) (local.get $vcol)))
        )
      )
      (local.set $vnot_traj (v128.not (i8x16.gt_u (v128.load offset=0x290000 (local.get $i)) (local.get $c_128))))

      ;; Select separation mode (0=hybrid, 1=chroma, 2=traj mask)
      (if (i32.eq (local.get $cv_mode) (i32.const 1))
        (then (local.set $vhuman (v128.and (local.get $vink) (local.get $vcol))))
        (else
          (if (i32.eq (local.get $cv_mode) (i32.const 2))
            (then (local.set $vhuman (v128.and (local.get $vink) (local.get $vnot_traj))))
            (else (local.set $vhuman (v128.and (local.get $vink) (v128.or (local.get $vcol) (local.get $vnot_traj)))))
          )
        )
      )

      ;; Pixels matching the sampled plotter ink are never human strokes
      (local.set $vhuman (v128.andnot (local.get $vhuman) (local.get $vplot)))

      ;; Arm occlusion freeze + temporal persistence counter
      (local.set $vprev (v128.load offset=0x3B0000 (local.get $i)))
      (local.set $vnext
        (v128.bitselect
          (i8x16.min_u (i8x16.add_sat_u (local.get $vprev) (local.get $c_one)) (local.get $c_pf))
          (i8x16.sub_sat_u (local.get $vprev) (local.get $c_one))
          (local.get $vhuman)))

      (if (local.get $use_arm)
        (then
          (local.set $varm (i8x16.gt_u (v128.load offset=0x2F0000 (local.get $i)) (local.get $c_128)))
          (local.set $vnext (v128.bitselect (local.get $vprev) (local.get $vnext) (local.get $varm)))
        )
      )

      (v128.store offset=0x3B0000 (local.get $i) (local.get $vnext))
      (v128.store offset=0x470000 (local.get $i) (i8x16.gt_u (local.get $vnext) (local.get $c_pfm1)))

      (local.set $i (i32.add (local.get $i) (i32.const 16)))
      (local.set $p (i32.add (local.get $p) (i32.const 64)))
      (br_if $loop16 (i32.le_u (i32.add (local.get $i) (i32.const 16)) (local.get $n)))
    )
  )

  ;; --------------------------------------------------------------------------
  ;; Internal helper: erode_3x3_simd(src_ptr, dst_ptr, tmp_ptr, w, h)
  ;; Pure 16-byte SIMD128 separable 3x3 binary erosion.
  ;; --------------------------------------------------------------------------
  (func $erode_3x3_simd
    (param $src i32) (param $dst i32) (param $tmp i32) (param $w i32) (param $h i32)
    (local $y i32) (local $x i32) (local $row i32) (local $wm1 i32) (local $hm1 i32)
    (local $sp i32) (local $tp i32) (local $dp i32)

    (local.set $wm1 (i32.sub (local.get $w) (i32.const 1)))
    (local.set $hm1 (i32.sub (local.get $h) (i32.const 1)))

    ;; Horizontal pass: tmp[x] = src[x-1] & src[x] & src[x+1]
    (local.set $y (i32.const 0))
    (loop $hy
      (local.set $row (i32.mul (local.get $y) (local.get $w)))
      (local.set $sp (i32.add (local.get $src) (local.get $row)))
      (local.set $tp (i32.add (local.get $tmp) (local.get $row)))
      (i32.store8 (local.get $tp) (i32.const 0))
      (i32.store8 (i32.add (local.get $tp) (local.get $wm1)) (i32.const 0))

      (local.set $x (i32.const 1))
      (loop $hx
        (v128.store (i32.add (local.get $tp) (local.get $x))
          (v128.and
            (v128.and
              (v128.load (i32.add (local.get $sp) (i32.sub (local.get $x) (i32.const 1))))
              (v128.load (i32.add (local.get $sp) (local.get $x))))
            (v128.load (i32.add (local.get $sp) (i32.add (local.get $x) (i32.const 1))))))
        (local.set $x (i32.add (local.get $x) (i32.const 16)))
        (br_if $hx (i32.lt_u (i32.add (local.get $x) (i32.const 16)) (local.get $w)))
      )
      (block $hdone
        (loop $htail
          (br_if $hdone (i32.ge_u (local.get $x) (local.get $wm1)))
          (i32.store8 (i32.add (local.get $tp) (local.get $x))
            (i32.and
              (i32.and
                (i32.load8_u (i32.add (local.get $sp) (i32.sub (local.get $x) (i32.const 1))))
                (i32.load8_u (i32.add (local.get $sp) (local.get $x))))
              (i32.load8_u (i32.add (local.get $sp) (i32.add (local.get $x) (i32.const 1))))))
          (local.set $x (i32.add (local.get $x) (i32.const 1)))
          (br $htail)
        )
      )
      (local.set $y (i32.add (local.get $y) (i32.const 1)))
      (br_if $hy (i32.lt_u (local.get $y) (local.get $h)))
    )

    ;; Zero top & bottom rows
    (memory.fill (local.get $dst) (i32.const 0) (local.get $w))
    (memory.fill (i32.add (local.get $dst) (i32.mul (local.get $hm1) (local.get $w))) (i32.const 0) (local.get $w))

    ;; Vertical pass: dst[y,x] = tmp[y-1,x] & tmp[y,x] & tmp[y+1,x]
    (local.set $y (i32.const 1))
    (loop $vy
      (local.set $row (i32.mul (local.get $y) (local.get $w)))
      (local.set $tp (i32.add (local.get $tmp) (local.get $row)))
      (local.set $dp (i32.add (local.get $dst) (local.get $row)))

      (local.set $x (i32.const 0))
      (loop $vx
        (v128.store (i32.add (local.get $dp) (local.get $x))
          (v128.and
            (v128.and
              (v128.load (i32.sub (i32.add (local.get $tp) (local.get $x)) (local.get $w)))
              (v128.load (i32.add (local.get $tp) (local.get $x))))
            (v128.load (i32.add (i32.add (local.get $tp) (local.get $x)) (local.get $w)))))
        (local.set $x (i32.add (local.get $x) (i32.const 16)))
        (br_if $vx (i32.le_u (i32.add (local.get $x) (i32.const 16)) (local.get $w)))
      )
      (block $vdone
        (loop $vtail
          (br_if $vdone (i32.ge_u (local.get $x) (local.get $w)))
          (i32.store8 (i32.add (local.get $dp) (local.get $x))
            (i32.and
              (i32.and
                (i32.load8_u (i32.sub (i32.add (local.get $tp) (local.get $x)) (local.get $w)))
                (i32.load8_u (i32.add (local.get $tp) (local.get $x))))
              (i32.load8_u (i32.add (i32.add (local.get $tp) (local.get $x)) (local.get $w)))))
          (local.set $x (i32.add (local.get $x) (i32.const 1)))
          (br $vtail)
        )
      )
      (local.set $y (i32.add (local.get $y) (i32.const 1)))
      (br_if $vy (i32.lt_u (local.get $y) (local.get $hm1)))
    )
  )

  ;; --------------------------------------------------------------------------
  ;; Internal helper: dilate_3x3_simd(src_ptr, dst_ptr, tmp_ptr, w, h)
  ;; Pure 16-byte SIMD128 separable 3x3 binary dilation.
  ;; --------------------------------------------------------------------------
  (func $dilate_3x3_simd
    (param $src i32) (param $dst i32) (param $tmp i32) (param $w i32) (param $h i32)
    (local $y i32) (local $x i32) (local $row i32) (local $wm1 i32) (local $hm1 i32)
    (local $sp i32) (local $tp i32) (local $dp i32)

    (local.set $wm1 (i32.sub (local.get $w) (i32.const 1)))
    (local.set $hm1 (i32.sub (local.get $h) (i32.const 1)))

    (local.set $y (i32.const 0))
    (loop $hy
      (local.set $row (i32.mul (local.get $y) (local.get $w)))
      (local.set $sp (i32.add (local.get $src) (local.get $row)))
      (local.set $tp (i32.add (local.get $tmp) (local.get $row)))
      (i32.store8 (local.get $tp) (i32.load8_u (local.get $sp)))
      (i32.store8 (i32.add (local.get $tp) (local.get $wm1)) (i32.load8_u (i32.add (local.get $sp) (local.get $wm1))))

      (local.set $x (i32.const 1))
      (loop $hx
        (v128.store (i32.add (local.get $tp) (local.get $x))
          (v128.or
            (v128.or
              (v128.load (i32.add (local.get $sp) (i32.sub (local.get $x) (i32.const 1))))
              (v128.load (i32.add (local.get $sp) (local.get $x))))
            (v128.load (i32.add (local.get $sp) (i32.add (local.get $x) (i32.const 1))))))
        (local.set $x (i32.add (local.get $x) (i32.const 16)))
        (br_if $hx (i32.lt_u (i32.add (local.get $x) (i32.const 16)) (local.get $w)))
      )
      (block $hdone
        (loop $htail
          (br_if $hdone (i32.ge_u (local.get $x) (local.get $wm1)))
          (i32.store8 (i32.add (local.get $tp) (local.get $x))
            (i32.or
              (i32.or
                (i32.load8_u (i32.add (local.get $sp) (i32.sub (local.get $x) (i32.const 1))))
                (i32.load8_u (i32.add (local.get $sp) (local.get $x))))
              (i32.load8_u (i32.add (local.get $sp) (i32.add (local.get $x) (i32.const 1))))))
          (local.set $x (i32.add (local.get $x) (i32.const 1)))
          (br $htail)
        )
      )
      (local.set $y (i32.add (local.get $y) (i32.const 1)))
      (br_if $hy (i32.lt_u (local.get $y) (local.get $h)))
    )

    (memory.copy (local.get $dst) (local.get $tmp) (local.get $w))
    (memory.copy
      (i32.add (local.get $dst) (i32.mul (local.get $hm1) (local.get $w)))
      (i32.add (local.get $tmp) (i32.mul (local.get $hm1) (local.get $w)))
      (local.get $w))

    (local.set $y (i32.const 1))
    (loop $vy
      (local.set $row (i32.mul (local.get $y) (local.get $w)))
      (local.set $tp (i32.add (local.get $tmp) (local.get $row)))
      (local.set $dp (i32.add (local.get $dst) (local.get $row)))

      (local.set $x (i32.const 0))
      (loop $vx
        (v128.store (i32.add (local.get $dp) (local.get $x))
          (v128.or
            (v128.or
              (v128.load (i32.sub (i32.add (local.get $tp) (local.get $x)) (local.get $w)))
              (v128.load (i32.add (local.get $tp) (local.get $x))))
            (v128.load (i32.add (i32.add (local.get $tp) (local.get $x)) (local.get $w)))))
        (local.set $x (i32.add (local.get $x) (i32.const 16)))
        (br_if $vx (i32.le_u (i32.add (local.get $x) (i32.const 16)) (local.get $w)))
      )
      (block $vdone
        (loop $vtail
          (br_if $vdone (i32.ge_u (local.get $x) (local.get $w)))
          (i32.store8 (i32.add (local.get $dp) (local.get $x))
            (i32.or
              (i32.or
                (i32.load8_u (i32.sub (i32.add (local.get $tp) (local.get $x)) (local.get $w)))
                (i32.load8_u (i32.add (local.get $tp) (local.get $x))))
              (i32.load8_u (i32.add (i32.add (local.get $tp) (local.get $x)) (local.get $w)))))
          (local.set $x (i32.add (local.get $x) (i32.const 1)))
          (br $vtail)
        )
      )
      (local.set $y (i32.add (local.get $y) (i32.const 1)))
      (br_if $vy (i32.lt_u (local.get $y) (local.get $hm1)))
    )
  )

  ;; --------------------------------------------------------------------------
  ;; build_fields_simd(w, h, workload, px_per_mm, denoise) -> well_count
  ;; --------------------------------------------------------------------------
  (func (export "build_fields_simd")
    (param $w i32) (param $h i32) (param $workload i32) (param $px_per_mm f32) (param $denoise i32)
    (result i32)

    (local $n i32) (local $i i32) (local $x i32) (local $y i32)
    (local $wm1 i32) (local $hm1 i32) (local $w2 i32)
    (local $well_count i32) (local $passes i32) (local $p i32)
    (local $sp i32) (local $cur i32) (local $cx i32) (local $cy i32)
    (local $sx f32) (local $sy f32) (local $cnt i32) (local $min_area i32)
    (local $dil_r i32) (local $y0 i32) (local $y1 i32) (local $x0 i32) (local $x1 i32)
    (local $yy i32) (local $xx i32) (local $r i32) (local $wi i32) (local $area_mm2 f32)
    (local $dp i32) (local $prev_row i32) (local $next_row i32)
    (local $d i32) (local $cand i32) (local $xb i32) (local $w2m2 i32)
    (local $v0 v128) (local $v1 v128) (local $v2 v128) (local $v3 v128) (local $v4 v128) (local $v5 v128)
    (local $vgx v128) (local $vgy v128) (local $vlen v128) (local $veps v128)
    (local $gx_f f32) (local $gy_f f32) (local $len_f f32)
    (local $c_zero v128) (local $c_one v128) (local $c_two v128) (local $c_three v128)
    (local $c_inf16 v128) (local $c_3 v128) (local $c_4 v128)
    (local $vbase i32) (local $g i32) (local $sh i32) (local $arm_v i32)

    (local.set $n (i32.mul (local.get $w) (local.get $h)))
    (local.set $wm1 (i32.sub (local.get $w) (i32.const 1)))
    (local.set $hm1 (i32.sub (local.get $h) (i32.const 1)))
    (local.set $w2 (i32.shl (local.get $w) (i32.const 1))) ;; row stride in bytes for u16 DIST
    (local.set $well_count (i32.const 0))

    ;; 1. Optional 3x3 binary opening (SIMD128)
    (if (local.get $denoise)
      (then
        (call $erode_3x3_simd (i32.const 0x470000) (i32.const 0x410000) (i32.const 0x4D0000) (local.get $w) (local.get $h))
        (call $dilate_3x3_simd (i32.const 0x410000) (i32.const 0x470000) (i32.const 0x4D0000) (local.get $w) (local.get $h))
      )
    )

    ;; 2. Build OBSTACLE_GRID (0x410000) via 16-byte SIMD128
    (local.set $c_zero (v128.const i32x4 0 0 0 0))
    (local.set $c_one (i8x16.splat (i32.const 1)))
    (local.set $c_two (i8x16.splat (i32.const 2)))

    (local.set $i (i32.const 0))
    (if (i32.eq (local.get $workload) (i32.const 1))
      (then
        (loop $g1
          (local.set $v0 (i8x16.ne (v128.load offset=0x470000 (local.get $i)) (local.get $c_zero)))
          (local.set $v1 (i8x16.ne (v128.load offset=0x350000 (local.get $i)) (local.get $c_zero)))
          (v128.store offset=0x410000 (local.get $i)
            (v128.bitselect (local.get $c_one)
              (v128.bitselect (local.get $c_two) (local.get $c_zero) (local.get $v1))
              (local.get $v0)))
          (local.set $i (i32.add (local.get $i) (i32.const 16)))
          (br_if $g1 (i32.lt_u (local.get $i) (local.get $n)))
        )
      )
      (else
        (loop $g0
          (local.set $v0 (i8x16.ne (v128.load offset=0x470000 (local.get $i)) (local.get $c_zero)))
          (v128.store offset=0x410000 (local.get $i) (v128.and (local.get $v0) (local.get $c_one)))
          (local.set $i (i32.add (local.get $i) (i32.const 16)))
          (br_if $g0 (i32.lt_u (local.get $i) (local.get $n)))
        )
      )
    )

    ;; 3. Workload 2 (Refraction & Gravity Wells): close thin plotter cuts + separable SIMD erosion + stack CC
    (if (i32.eq (local.get $workload) (i32.const 2))
      (then
        ;; Morphological closing (2x dilate + 2x erode) on TMP_A heals thin black plotter lines
        ;; that orbit across purple gravity wells so wells never split or vanish.
        (call $dilate_3x3_simd (i32.const 0x470000) (i32.const 0x4D0000) (i32.const 0x530000) (local.get $w) (local.get $h))
        (call $dilate_3x3_simd (i32.const 0x4D0000) (i32.const 0x470000) (i32.const 0x530000) (local.get $w) (local.get $h))
        (call $erode_3x3_simd  (i32.const 0x470000) (i32.const 0x4D0000) (i32.const 0x530000) (local.get $w) (local.get $h))
        (call $erode_3x3_simd  (i32.const 0x4D0000) (i32.const 0x470000) (i32.const 0x530000) (local.get $w) (local.get $h))

        (local.set $passes (i32.trunc_f32_s (f32.nearest (f32.mul (f32.const 1.5) (local.get $px_per_mm)))))
        (if (i32.lt_s (local.get $passes) (i32.const 2)) (then (local.set $passes (i32.const 2))))
        (if (i32.gt_s (local.get $passes) (i32.const 6)) (then (local.set $passes (i32.const 6))))

        (local.set $p (i32.const 0))
        (loop $eloop
          (call $erode_3x3_simd (i32.const 0x470000) (i32.const 0x4D0000) (i32.const 0x530000) (local.get $w) (local.get $h))
          (memory.copy (i32.const 0x470000) (i32.const 0x4D0000) (local.get $n))
          (local.set $p (i32.add (local.get $p) (i32.const 1)))
          (br_if $eloop (i32.lt_u (local.get $p) (local.get $passes)))
        )

        ;; Connected components on eroded thick cores in TMP_A (0x470000), visited in TMP_B (0x4D0000)
        (memory.fill (i32.const 0x4D0000) (i32.const 0) (local.get $n))
        (local.set $dil_r (i32.add (local.get $passes) (i32.const 2)))
        (local.set $min_area (i32.trunc_f32_u (f32.mul (f32.const 2.0) (f32.mul (local.get $px_per_mm) (local.get $px_per_mm)))))

        (local.set $i (i32.const 0))
        (loop $ccloop
          (if (i32.and
                (i32.ne (i32.load8_u offset=0x470000 (local.get $i)) (i32.const 0))
                (i32.eq (i32.load8_u offset=0x4D0000 (local.get $i)) (i32.const 0)))
            (then
              (i32.store offset=0xBC0000 (i32.const 0) (local.get $i))
              (local.set $sp (i32.const 1))
              (i32.store8 offset=0x4D0000 (local.get $i) (i32.const 1))
              (local.set $sx (f32.const 0.0))
              (local.set $sy (f32.const 0.0))
              (local.set $cnt (i32.const 0))

              (loop $dfs
                (local.set $sp (i32.sub (local.get $sp) (i32.const 1)))
                (local.set $cur (i32.load offset=0xBC0000 (i32.shl (local.get $sp) (i32.const 2))))
                (local.set $cx (i32.rem_u (local.get $cur) (local.get $w)))
                (local.set $cy (i32.div_u (local.get $cur) (local.get $w)))
                (local.set $sx (f32.add (local.get $sx) (f32.convert_i32_u (local.get $cx))))
                (local.set $sy (f32.add (local.get $sy) (f32.convert_i32_u (local.get $cy))))
                (local.set $cnt (i32.add (local.get $cnt) (i32.const 1)))

                ;; Tag surrounding human ink as type 3 (gravity lens)
                (local.set $y0 (i32.sub (local.get $cy) (local.get $dil_r)))
                (if (i32.lt_s (local.get $y0) (i32.const 0)) (then (local.set $y0 (i32.const 0))))
                (local.set $y1 (i32.add (local.get $cy) (local.get $dil_r)))
                (if (i32.gt_s (local.get $y1) (local.get $hm1)) (then (local.set $y1 (local.get $hm1))))
                (local.set $x0 (i32.sub (local.get $cx) (local.get $dil_r)))
                (if (i32.lt_s (local.get $x0) (i32.const 0)) (then (local.set $x0 (i32.const 0))))
                (local.set $x1 (i32.add (local.get $cx) (local.get $dil_r)))
                (if (i32.gt_s (local.get $x1) (local.get $wm1)) (then (local.set $x1 (local.get $wm1))))

                (local.set $yy (local.get $y0))
                (loop $ty
                  (local.set $r (i32.mul (local.get $yy) (local.get $w)))
                  (local.set $xx (local.get $x0))
                  (loop $tx
                    (if (i32.eq (i32.load8_u offset=0x410000 (i32.add (local.get $r) (local.get $xx))) (i32.const 1))
                      (then (i32.store8 offset=0x410000 (i32.add (local.get $r) (local.get $xx)) (i32.const 3)))
                    )
                    (local.set $xx (i32.add (local.get $xx) (i32.const 1)))
                    (br_if $tx (i32.le_s (local.get $xx) (local.get $x1)))
                  )
                  (local.set $yy (i32.add (local.get $yy) (i32.const 1)))
                  (br_if $ty (i32.le_s (local.get $yy) (local.get $y1)))
                )

                ;; 4-connected neighbors
                (if (i32.gt_u (local.get $cx) (i32.const 0))
                  (then
                    (local.set $r (i32.sub (local.get $cur) (i32.const 1)))
                    (if (i32.and (i32.ne (i32.load8_u offset=0x470000 (local.get $r)) (i32.const 0))
                                 (i32.eq (i32.load8_u offset=0x4D0000 (local.get $r)) (i32.const 0)))
                      (then
                        (i32.store8 offset=0x4D0000 (local.get $r) (i32.const 1))
                        (i32.store offset=0xBC0000 (i32.shl (local.get $sp) (i32.const 2)) (local.get $r))
                        (local.set $sp (i32.add (local.get $sp) (i32.const 1)))
                      )
                    )
                  )
                )
                (if (i32.lt_u (local.get $cx) (local.get $wm1))
                  (then
                    (local.set $r (i32.add (local.get $cur) (i32.const 1)))
                    (if (i32.and (i32.ne (i32.load8_u offset=0x470000 (local.get $r)) (i32.const 0))
                                 (i32.eq (i32.load8_u offset=0x4D0000 (local.get $r)) (i32.const 0)))
                      (then
                        (i32.store8 offset=0x4D0000 (local.get $r) (i32.const 1))
                        (i32.store offset=0xBC0000 (i32.shl (local.get $sp) (i32.const 2)) (local.get $r))
                        (local.set $sp (i32.add (local.get $sp) (i32.const 1)))
                      )
                    )
                  )
                )
                (if (i32.gt_u (local.get $cy) (i32.const 0))
                  (then
                    (local.set $r (i32.sub (local.get $cur) (local.get $w)))
                    (if (i32.and (i32.ne (i32.load8_u offset=0x470000 (local.get $r)) (i32.const 0))
                                 (i32.eq (i32.load8_u offset=0x4D0000 (local.get $r)) (i32.const 0)))
                      (then
                        (i32.store8 offset=0x4D0000 (local.get $r) (i32.const 1))
                        (i32.store offset=0xBC0000 (i32.shl (local.get $sp) (i32.const 2)) (local.get $r))
                        (local.set $sp (i32.add (local.get $sp) (i32.const 1)))
                      )
                    )
                  )
                )
                (if (i32.lt_u (local.get $cy) (local.get $hm1))
                  (then
                    (local.set $r (i32.add (local.get $cur) (local.get $w)))
                    (if (i32.and (i32.ne (i32.load8_u offset=0x470000 (local.get $r)) (i32.const 0))
                                 (i32.eq (i32.load8_u offset=0x4D0000 (local.get $r)) (i32.const 0)))
                      (then
                        (i32.store8 offset=0x4D0000 (local.get $r) (i32.const 1))
                        (i32.store offset=0xBC0000 (i32.shl (local.get $sp) (i32.const 2)) (local.get $r))
                        (local.set $sp (i32.add (local.get $sp) (i32.const 1)))
                      )
                    )
                  )
                )

                (br_if $dfs (i32.gt_u (local.get $sp) (i32.const 0)))
              )

              (if (i32.and (i32.ge_u (local.get $cnt) (local.get $min_area))
                           (i32.lt_u (local.get $well_count) (i32.const 32)))
                (then
                  (local.set $wi (i32.mul (local.get $well_count) (i32.const 12)))
                  (f32.store offset=0xD20000 (local.get $wi)
                    (f32.div (f32.div (local.get $sx) (f32.convert_i32_u (local.get $cnt))) (local.get $px_per_mm)))
                  (f32.store offset=0xD20004 (local.get $wi)
                    (f32.div (f32.div (local.get $sy) (f32.convert_i32_u (local.get $cnt))) (local.get $px_per_mm)))
                  (local.set $area_mm2
                    (f32.div (f32.convert_i32_u (local.get $cnt)) (f32.mul (local.get $px_per_mm) (local.get $px_per_mm))))
                  (f32.store offset=0xD20008 (local.get $wi)
                    (f32.min (f32.const 3.2) (f32.add (f32.const 0.7) (f32.mul (f32.sqrt (local.get $area_mm2)) (f32.const 0.45)))))
                  (local.set $well_count (i32.add (local.get $well_count) (i32.const 1)))
                )
              )
            )
          )
          (local.set $i (i32.add (local.get $i) (i32.const 1)))
          (br_if $ccloop (i32.lt_u (local.get $i) (local.get $n)))
        )
      )
    )

    ;; 4. SIMD128 Init of u16 3-4 Chamfer Distance Field (0x590000)
    ;;    Solid walls (grid==1 or grid==2) -> 0, Free space -> 30000 (INF)
    (local.set $c_inf16 (i16x8.splat (i32.const 30000)))
    (local.set $i (i32.const 0))
    (loop $dinit
      (local.set $v0 (v128.load offset=0x410000 (local.get $i)))
      ;; solid = (v == 1) | (v == 2)
      (local.set $v1 (v128.or (i8x16.eq (local.get $v0) (local.get $c_one))
                              (i8x16.eq (local.get $v0) (local.get $c_two))))
      ;; Unpack 16 mask bytes into two u16x8 vectors: solid -> 0, free -> 30000
      (v128.store offset=0x590000 (i32.shl (local.get $i) (i32.const 1))
        (v128.andnot (local.get $c_inf16) (i16x8.extend_low_i8x16_s (local.get $v1))))
      (v128.store offset=0x590010 (i32.shl (local.get $i) (i32.const 1))
        (v128.andnot (local.get $c_inf16) (i16x8.extend_high_i8x16_s (local.get $v1))))
      (local.set $i (i32.add (local.get $i) (i32.const 16)))
      (br_if $dinit (i32.lt_u (local.get $i) (local.get $n)))
    )

    ;; 5. Hybrid SIMD128 + Horizontal Sweep 3-4 Chamfer Distance Transform (u16!)
    ;;    Forward pass: x=0 border + SIMD128 vertical/diagonal min + right scalar tail,
    ;;    then tight register-carried horizontal sweep (left-to-right)!
    (local.set $c_3 (i16x8.splat (i32.const 3)))
    (local.set $c_4 (i16x8.splat (i32.const 4)))
    (local.set $w2m2 (i32.sub (local.get $w2) (i32.const 2)))

    (local.set $y (i32.const 1))
    (loop $fwd_y
      (local.set $dp (i32.add (i32.const 0x590000) (i32.mul (local.get $y) (local.get $w2))))
      (local.set $prev_row (i32.sub (local.get $dp) (local.get $w2)))

      ;; x = 0 vertical + right-diagonal from prev_row
      (local.set $d (i32.load16_u (local.get $dp)))
      (local.set $cand (i32.add (i32.load16_u (local.get $prev_row)) (i32.const 3)))
      (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
      (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $prev_row) (i32.const 2))) (i32.const 4)))
      (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
      (i32.store16 (local.get $dp) (local.get $d))

      ;; 5a. SIMD128 vertical + diagonal min (8 u16 pixels per iteration!)
      (local.set $x (i32.const 2)) ;; byte offset for x=1
      (loop $fwd_simd
        (local.set $v0 (v128.load (i32.add (local.get $dp) (local.get $x))))
        (local.set $v1 (i16x8.add_sat_u (v128.load (i32.add (local.get $prev_row) (local.get $x))) (local.get $c_3)))
        (local.set $v2 (i16x8.add_sat_u (v128.load (i32.add (local.get $prev_row) (i32.sub (local.get $x) (i32.const 2)))) (local.get $c_4)))
        (local.set $v3 (i16x8.add_sat_u (v128.load (i32.add (local.get $prev_row) (i32.add (local.get $x) (i32.const 2)))) (local.get $c_4)))
        (v128.store (i32.add (local.get $dp) (local.get $x))
          (i16x8.min_u (i16x8.min_u (local.get $v0) (local.get $v1))
                       (i16x8.min_u (local.get $v2) (local.get $v3))))
        (local.set $x (i32.add (local.get $x) (i32.const 16)))
        (br_if $fwd_simd (i32.lt_u (i32.add (local.get $x) (i32.const 16)) (local.get $w2)))
      )
      ;; Right scalar tail for x in [x .. w2m2 - 2]
      (block $fwd_tdone
        (loop $fwd_tail
          (br_if $fwd_tdone (i32.ge_u (local.get $x) (local.get $w2m2)))
          (local.set $d (i32.load16_u (i32.add (local.get $dp) (local.get $x))))
          (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $prev_row) (local.get $x))) (i32.const 3)))
          (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
          (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $prev_row) (i32.sub (local.get $x) (i32.const 2)))) (i32.const 4)))
          (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
          (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $prev_row) (i32.add (local.get $x) (i32.const 2)))) (i32.const 4)))
          (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
          (i32.store16 (i32.add (local.get $dp) (local.get $x)) (local.get $d))
          (local.set $x (i32.add (local.get $x) (i32.const 2)))
          (br $fwd_tail)
        )
      )
      ;; Rightmost column x = w-1 (byte w2m2)
      (local.set $d (i32.load16_u (i32.add (local.get $dp) (local.get $w2m2))))
      (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $prev_row) (local.get $w2m2))) (i32.const 3)))
      (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
      (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $prev_row) (i32.sub (local.get $w2m2) (i32.const 2)))) (i32.const 4)))
      (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
      (i32.store16 (i32.add (local.get $dp) (local.get $w2m2)) (local.get $d))

      ;; 5b. Fast left-to-right register-carried horizontal pass: d[x] = min(d[x], d[x-1] + 3)
      (local.set $d (i32.load16_u (local.get $dp)))
      (local.set $x (i32.const 2))
      (loop $fwd_h
        (local.set $cand (i32.load16_u (i32.add (local.get $dp) (local.get $x))))
        (local.set $d (i32.add (local.get $d) (i32.const 3)))
        (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
        (i32.store16 (i32.add (local.get $dp) (local.get $x)) (local.get $d))
        (local.set $x (i32.add (local.get $x) (i32.const 2)))
        (br_if $fwd_h (i32.lt_u (local.get $x) (local.get $w2)))
      )

      (local.set $y (i32.add (local.get $y) (i32.const 1)))
      (br_if $fwd_y (i32.lt_u (local.get $y) (local.get $h)))
    )

    ;; Backward pass: x=0 border + SIMD128 vertical/diagonal min + right scalar tail + right-to-left horizontal sweep
    (local.set $y (i32.sub (local.get $h) (i32.const 2)))
    (loop $bwd_y
      (local.set $dp (i32.add (i32.const 0x590000) (i32.mul (local.get $y) (local.get $w2))))
      (local.set $next_row (i32.add (local.get $dp) (local.get $w2)))

      ;; x = 0 vertical + right-diagonal from next_row
      (local.set $d (i32.load16_u (local.get $dp)))
      (local.set $cand (i32.add (i32.load16_u (local.get $next_row)) (i32.const 3)))
      (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
      (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $next_row) (i32.const 2))) (i32.const 4)))
      (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
      (i32.store16 (local.get $dp) (local.get $d))

      (local.set $x (i32.const 2))
      (loop $bwd_simd
        (local.set $v0 (v128.load (i32.add (local.get $dp) (local.get $x))))
        (local.set $v1 (i16x8.add_sat_u (v128.load (i32.add (local.get $next_row) (local.get $x))) (local.get $c_3)))
        (local.set $v2 (i16x8.add_sat_u (v128.load (i32.add (local.get $next_row) (i32.sub (local.get $x) (i32.const 2)))) (local.get $c_4)))
        (local.set $v3 (i16x8.add_sat_u (v128.load (i32.add (local.get $next_row) (i32.add (local.get $x) (i32.const 2)))) (local.get $c_4)))
        (v128.store (i32.add (local.get $dp) (local.get $x))
          (i16x8.min_u (i16x8.min_u (local.get $v0) (local.get $v1))
                       (i16x8.min_u (local.get $v2) (local.get $v3))))
        (local.set $x (i32.add (local.get $x) (i32.const 16)))
        (br_if $bwd_simd (i32.lt_u (i32.add (local.get $x) (i32.const 16)) (local.get $w2)))
      )
      (block $bwd_tdone
        (loop $bwd_tail
          (br_if $bwd_tdone (i32.ge_u (local.get $x) (local.get $w2m2)))
          (local.set $d (i32.load16_u (i32.add (local.get $dp) (local.get $x))))
          (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $next_row) (local.get $x))) (i32.const 3)))
          (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
          (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $next_row) (i32.sub (local.get $x) (i32.const 2)))) (i32.const 4)))
          (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
          (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $next_row) (i32.add (local.get $x) (i32.const 2)))) (i32.const 4)))
          (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
          (i32.store16 (i32.add (local.get $dp) (local.get $x)) (local.get $d))
          (local.set $x (i32.add (local.get $x) (i32.const 2)))
          (br $bwd_tail)
        )
      )
      ;; Rightmost column x = w-1 (byte w2m2)
      (local.set $d (i32.load16_u (i32.add (local.get $dp) (local.get $w2m2))))
      (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $next_row) (local.get $w2m2))) (i32.const 3)))
      (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
      (local.set $cand (i32.add (i32.load16_u (i32.add (local.get $next_row) (i32.sub (local.get $w2m2) (i32.const 2)))) (i32.const 4)))
      (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
      (i32.store16 (i32.add (local.get $dp) (local.get $w2m2)) (local.get $d))

      (local.set $x (local.get $w2m2))
      (local.set $d (i32.load16_u (i32.add (local.get $dp) (local.get $x))))
      (local.set $x (i32.sub (local.get $x) (i32.const 2)))
      (loop $bwd_h
        (local.set $cand (i32.load16_u (i32.add (local.get $dp) (local.get $x))))
        (local.set $d (i32.add (local.get $d) (i32.const 3)))
        (local.set $d (select (local.get $cand) (local.get $d) (i32.lt_u (local.get $cand) (local.get $d))))
        (i32.store16 (i32.add (local.get $dp) (local.get $x)) (local.get $d))
        (local.set $x (i32.sub (local.get $x) (i32.const 2)))
        (br_if $bwd_h (i32.ge_s (local.get $x) (i32.const 0)))
      )

      (local.set $y (i32.sub (local.get $y) (i32.const 1)))
      (br_if $bwd_y (i32.ge_s (local.get $y) (i32.const 0)))
    )

    ;; 6. SIMD128 f32x4 3x3 Sobel Normal Field (8 pixels per iter + full right-edge scalar tail!)
    ;;    Smooths Chamfer staircase quantization for accurate curved/diagonal reflection normals.
    (local.set $veps (f32x4.splat (f32.const 1e-6)))
    (local.set $y (i32.const 1))
    (loop $ny_loop
      (local.set $r (i32.mul (local.get $y) (local.get $w)))
      (local.set $dp (i32.add (i32.const 0x590000) (i32.shl (local.get $r) (i32.const 1))))
      (local.set $prev_row (i32.sub (local.get $dp) (local.get $w2)))
      (local.set $next_row (i32.add (local.get $dp) (local.get $w2)))
      (local.set $x (i32.const 1))
      (loop $nx_loop
        (local.set $xb (i32.shl (local.get $x) (i32.const 1)))
        ;; Load 6 outer-column neighbors (top/mid/bot at x-1 and x+1)
        (local.set $v2 (v128.load (i32.add (local.get $prev_row) (i32.sub (local.get $xb) (i32.const 2))))) ;; TL
        (local.set $v3 (v128.load (i32.add (local.get $prev_row) (i32.add (local.get $xb) (i32.const 2))))) ;; TR
        (local.set $v4 (v128.load (i32.add (local.get $next_row) (i32.sub (local.get $xb) (i32.const 2))))) ;; BL
        (local.set $v5 (v128.load (i32.add (local.get $next_row) (i32.add (local.get $xb) (i32.const 2))))) ;; BR

        ;; gx = (TR - TL) + 2*(MR - ML) + (BR - BL)   (all diffs in [-8, 8], sum in [-32, 32], zero i16 overflow)
        (local.set $v0
          (i16x8.add
            (i16x8.add (i16x8.sub (local.get $v3) (local.get $v2))
                       (i16x8.sub (local.get $v5) (local.get $v4)))
            (i16x8.shl
              (i16x8.sub
                (v128.load (i32.add (local.get $dp) (i32.add (local.get $xb) (i32.const 2))))
                (v128.load (i32.add (local.get $dp) (i32.sub (local.get $xb) (i32.const 2)))))
              (i32.const 1))))

        ;; gy = (BL - TL) + 2*(BM - TM) + (BR - TR)
        (local.set $v1
          (i16x8.add
            (i16x8.add (i16x8.sub (local.get $v4) (local.get $v2))
                       (i16x8.sub (local.get $v5) (local.get $v3)))
            (i16x8.shl
              (i16x8.sub
                (v128.load (i32.add (local.get $next_row) (local.get $xb)))
                (v128.load (i32.add (local.get $prev_row) (local.get $xb))))
              (i32.const 1))))

        ;; Low 4 pixels -> f32x4 normalize -> store NORM_X, NORM_Y
        (local.set $vgx (f32x4.convert_i32x4_s (i32x4.extend_low_i16x8_s (local.get $v0))))
        (local.set $vgy (f32x4.convert_i32x4_s (i32x4.extend_low_i16x8_s (local.get $v1))))
        (local.set $vlen (f32x4.sqrt (f32x4.add (f32x4.add (f32x4.mul (local.get $vgx) (local.get $vgx))
                                                           (f32x4.mul (local.get $vgy) (local.get $vgy)))
                                                (local.get $veps))))
        (local.set $vbase (i32.shl (i32.add (local.get $r) (local.get $x)) (i32.const 2)))
        (v128.store offset=0x640000 (local.get $vbase) (f32x4.div (local.get $vgx) (local.get $vlen)))
        (v128.store offset=0x7A0000 (local.get $vbase) (f32x4.div (local.get $vgy) (local.get $vlen)))

        ;; High 4 pixels -> f32x4 normalize -> store NORM_X, NORM_Y
        (local.set $vgx (f32x4.convert_i32x4_s (i32x4.extend_high_i16x8_s (local.get $v0))))
        (local.set $vgy (f32x4.convert_i32x4_s (i32x4.extend_high_i16x8_s (local.get $v1))))
        (local.set $vlen (f32x4.sqrt (f32x4.add (f32x4.add (f32x4.mul (local.get $vgx) (local.get $vgx))
                                                           (f32x4.mul (local.get $vgy) (local.get $vgy)))
                                                (local.get $veps))))
        (v128.store offset=0x640010 (local.get $vbase) (f32x4.div (local.get $vgx) (local.get $vlen)))
        (v128.store offset=0x7A0010 (local.get $vbase) (f32x4.div (local.get $vgy) (local.get $vlen)))

        (local.set $x (i32.add (local.get $x) (i32.const 8)))
        (br_if $nx_loop (i32.le_u (i32.add (local.get $x) (i32.const 8)) (local.get $wm1)))
      )

      ;; Right-edge scalar tail for remaining interior columns x < wm1
      (block $nx_tdone
        (loop $nx_tail
          (br_if $nx_tdone (i32.ge_u (local.get $x) (local.get $wm1)))
          (local.set $xb (i32.shl (local.get $x) (i32.const 1)))
          (local.set $gx_f
            (f32.convert_i32_s
              (i32.add
                (i32.add
                  (i32.sub (i32.load16_u (i32.add (local.get $prev_row) (i32.add (local.get $xb) (i32.const 2))))
                           (i32.load16_u (i32.add (local.get $prev_row) (i32.sub (local.get $xb) (i32.const 2)))))
                  (i32.sub (i32.load16_u (i32.add (local.get $next_row) (i32.add (local.get $xb) (i32.const 2))))
                           (i32.load16_u (i32.add (local.get $next_row) (i32.sub (local.get $xb) (i32.const 2))))))
                (i32.shl
                  (i32.sub (i32.load16_u (i32.add (local.get $dp) (i32.add (local.get $xb) (i32.const 2))))
                           (i32.load16_u (i32.add (local.get $dp) (i32.sub (local.get $xb) (i32.const 2)))))
                  (i32.const 1)))))
          (local.set $gy_f
            (f32.convert_i32_s
              (i32.add
                (i32.add
                  (i32.sub (i32.load16_u (i32.add (local.get $next_row) (i32.sub (local.get $xb) (i32.const 2))))
                           (i32.load16_u (i32.add (local.get $prev_row) (i32.sub (local.get $xb) (i32.const 2)))))
                  (i32.sub (i32.load16_u (i32.add (local.get $next_row) (i32.add (local.get $xb) (i32.const 2))))
                           (i32.load16_u (i32.add (local.get $prev_row) (i32.add (local.get $xb) (i32.const 2))))))
                (i32.shl
                  (i32.sub (i32.load16_u (i32.add (local.get $next_row) (local.get $xb)))
                           (i32.load16_u (i32.add (local.get $prev_row) (local.get $xb))))
                  (i32.const 1)))))
          (local.set $len_f
            (f32.sqrt (f32.add (f32.add (f32.mul (local.get $gx_f) (local.get $gx_f))
                                        (f32.mul (local.get $gy_f) (local.get $gy_f)))
                               (f32.const 1e-6))))
          (local.set $vbase (i32.shl (i32.add (local.get $r) (local.get $x)) (i32.const 2)))
          (f32.store offset=0x640000 (local.get $vbase) (f32.div (local.get $gx_f) (local.get $len_f)))
          (f32.store offset=0x7A0000 (local.get $vbase) (f32.div (local.get $gy_f) (local.get $len_f)))
          (local.set $x (i32.add (local.get $x) (i32.const 1)))
          (br $nx_tail)
        )
      )
      (local.set $y (i32.add (local.get $y) (i32.const 1)))
      (br_if $ny_loop (i32.lt_u (local.get $y) (local.get $hm1)))
    )

    ;; 7. Fast RGBA Debug Visualization into VIS_RGBA (0x900000) using packed u32 stores
    (local.set $i (i32.const 0))
    (local.set $vbase (i32.const 0x900000))
    (loop $vis_loop
      (local.set $g (i32.load8_u offset=0x410000 (local.get $i)))
      (if (local.get $g)
        (then
          (if (i32.eq (local.get $g) (i32.const 1))
            (then (i32.store (local.get $vbase) (i32.const 0xFFFFDC00))) ;; Cyan RGBA(0,220,255,255)
            (else
              (if (i32.eq (local.get $g) (i32.const 2))
                (then (i32.store (local.get $vbase) (i32.const 0xFF0B9EF5))) ;; Amber RGBA(245,158,11,255)
                (else (i32.store (local.get $vbase) (i32.const 0xFFFC84C0))) ;; Purple RGBA(192,132,252,255)
              )
            )
          )
        )
        (else
          (local.set $arm_v (i32.load8_u offset=0x2F0000 (local.get $i)))
          (if (i32.gt_u (local.get $arm_v) (i32.const 128))
            (then (i32.store (local.get $vbase) (i32.const 0xFF2D1C6E))) ;; Rose arm shadow
            (else
              (local.set $d (i32.load16_u offset=0x590000 (i32.shl (local.get $i) (i32.const 1))))
              (if (i32.lt_u (local.get $d) (i32.const 36))
                (then
                  (local.set $sh (i32.add (i32.const 18) (i32.sub (i32.const 36) (local.get $d))))
                  (i32.store (local.get $vbase)
                    (i32.or (i32.const 0xFF060000)
                      (i32.or (local.get $sh)
                        (i32.or (i32.shl (local.get $sh) (i32.const 8))
                                (i32.shl (local.get $sh) (i32.const 16))))))
                )
                (else (i32.store (local.get $vbase) (i32.const 0xFF181212)))
              )
            )
          )
        )
      )
      (local.set $i (i32.add (local.get $i) (i32.const 1)))
      (local.set $vbase (i32.add (local.get $vbase) (i32.const 4)))
      (br_if $vis_loop (i32.lt_u (local.get $i) (local.get $n)))
    )

    (local.get $well_count)
  )
)
