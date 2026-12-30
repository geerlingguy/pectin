; ctz, clz and popcount at every width, and round. Each kernel stores its results
; 8 bytes apart, in the order test_bits.c expects: the four values 0, 1, the top bit
; and 0x5A5A..., one at a time and then as two vectors of two. The funnel shifts take their
; values through air.max.u, or LLVM would calculate them before the translator sees them.
target datalayout = "e-p:64:64:64-i1:8:8-i8:8:8-i16:16:16-i32:32:32-i64:64:64-f32:32:32-f64:64:64-v16:16:16-v24:32:32-v32:32:32-v48:64:64-v64:64:64-v96:128:128-v128:128:128-v192:256:256-v256:256:256-v512:512:512-v1024:1024:1024-n8:16:32"
target triple = "air64_v29-apple-macosx27.2.0"

define void @bits_fshl_8(ptr addrspace(1) %out) {
  %hi = call i8 @air.max.u.i8(i8 -17, i8 0)
  %lo = call i8 @air.max.u.i8(i8 121, i8 0)
  %n0 = call i8 @air.max.u.i8(i8 0, i8 0)
  %n1 = call i8 @air.max.u.i8(i8 5, i8 0)
  %n2 = call i8 @air.max.u.i8(i8 7, i8 0)
  %n3 = call i8 @air.max.u.i8(i8 11, i8 0)
  %s0 = call i8 @llvm.fshl.i8(i8 %hi, i8 %lo, i8 %n0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i8 %s0, ptr addrspace(1) %p0, align 1
  %s1 = call i8 @llvm.fshl.i8(i8 %hi, i8 %lo, i8 %n1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i8 %s1, ptr addrspace(1) %p1, align 1
  %s2 = call i8 @llvm.fshl.i8(i8 %hi, i8 %lo, i8 %n2)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i8 %s2, ptr addrspace(1) %p2, align 1
  %s3 = call i8 @llvm.fshl.i8(i8 %hi, i8 %lo, i8 %n3)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i8 %s3, ptr addrspace(1) %p3, align 1
  %r0 = call i8 @llvm.fshl.i8(i8 %hi, i8 %hi, i8 %n0)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i8 %r0, ptr addrspace(1) %p4, align 1
  %r1 = call i8 @llvm.fshl.i8(i8 %hi, i8 %hi, i8 %n1)
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i8 %r1, ptr addrspace(1) %p5, align 1
  %r2 = call i8 @llvm.fshl.i8(i8 %hi, i8 %hi, i8 %n2)
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i8 %r2, ptr addrspace(1) %p6, align 1
  %r3 = call i8 @llvm.fshl.i8(i8 %hi, i8 %hi, i8 %n3)
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i8 %r3, ptr addrspace(1) %p7, align 1
  %vh = call <2 x i8> @air.max.u.v2i8(<2 x i8> <i8 -17, i8 121>, <2 x i8> zeroinitializer)
  %vl = call <2 x i8> @air.max.u.v2i8(<2 x i8> <i8 121, i8 -17>, <2 x i8> zeroinitializer)
  %v = call <2 x i8> @llvm.fshl.v2i8(<2 x i8> %vh, <2 x i8> %vl, <2 x i8> <i8 5, i8 7>)
  %e0 = extractelement <2 x i8> %v, i32 0
  %p8 = getelementptr i8, ptr addrspace(1) %out, i64 64
  store i8 %e0, ptr addrspace(1) %p8, align 1
  %e1 = extractelement <2 x i8> %v, i32 1
  %p9 = getelementptr i8, ptr addrspace(1) %out, i64 72
  store i8 %e1, ptr addrspace(1) %p9, align 1
  ret void
}

define void @bits_fshr_8(ptr addrspace(1) %out) {
  %hi = call i8 @air.max.u.i8(i8 -17, i8 0)
  %lo = call i8 @air.max.u.i8(i8 121, i8 0)
  %n0 = call i8 @air.max.u.i8(i8 0, i8 0)
  %n1 = call i8 @air.max.u.i8(i8 5, i8 0)
  %n2 = call i8 @air.max.u.i8(i8 7, i8 0)
  %n3 = call i8 @air.max.u.i8(i8 11, i8 0)
  %s0 = call i8 @llvm.fshr.i8(i8 %hi, i8 %lo, i8 %n0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i8 %s0, ptr addrspace(1) %p0, align 1
  %s1 = call i8 @llvm.fshr.i8(i8 %hi, i8 %lo, i8 %n1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i8 %s1, ptr addrspace(1) %p1, align 1
  %s2 = call i8 @llvm.fshr.i8(i8 %hi, i8 %lo, i8 %n2)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i8 %s2, ptr addrspace(1) %p2, align 1
  %s3 = call i8 @llvm.fshr.i8(i8 %hi, i8 %lo, i8 %n3)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i8 %s3, ptr addrspace(1) %p3, align 1
  %r0 = call i8 @llvm.fshr.i8(i8 %hi, i8 %hi, i8 %n0)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i8 %r0, ptr addrspace(1) %p4, align 1
  %r1 = call i8 @llvm.fshr.i8(i8 %hi, i8 %hi, i8 %n1)
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i8 %r1, ptr addrspace(1) %p5, align 1
  %r2 = call i8 @llvm.fshr.i8(i8 %hi, i8 %hi, i8 %n2)
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i8 %r2, ptr addrspace(1) %p6, align 1
  %r3 = call i8 @llvm.fshr.i8(i8 %hi, i8 %hi, i8 %n3)
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i8 %r3, ptr addrspace(1) %p7, align 1
  %vh = call <2 x i8> @air.max.u.v2i8(<2 x i8> <i8 -17, i8 121>, <2 x i8> zeroinitializer)
  %vl = call <2 x i8> @air.max.u.v2i8(<2 x i8> <i8 121, i8 -17>, <2 x i8> zeroinitializer)
  %v = call <2 x i8> @llvm.fshr.v2i8(<2 x i8> %vh, <2 x i8> %vl, <2 x i8> <i8 5, i8 7>)
  %e0 = extractelement <2 x i8> %v, i32 0
  %p8 = getelementptr i8, ptr addrspace(1) %out, i64 64
  store i8 %e0, ptr addrspace(1) %p8, align 1
  %e1 = extractelement <2 x i8> %v, i32 1
  %p9 = getelementptr i8, ptr addrspace(1) %out, i64 72
  store i8 %e1, ptr addrspace(1) %p9, align 1
  ret void
}

define void @bits_fshl_16(ptr addrspace(1) %out) {
  %hi = call i16 @air.max.u.i16(i16 -12817, i16 0)
  %lo = call i16 @air.max.u.i16(i16 22137, i16 0)
  %n0 = call i16 @air.max.u.i16(i16 0, i16 0)
  %n1 = call i16 @air.max.u.i16(i16 5, i16 0)
  %n2 = call i16 @air.max.u.i16(i16 15, i16 0)
  %n3 = call i16 @air.max.u.i16(i16 19, i16 0)
  %s0 = call i16 @llvm.fshl.i16(i16 %hi, i16 %lo, i16 %n0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i16 %s0, ptr addrspace(1) %p0, align 2
  %s1 = call i16 @llvm.fshl.i16(i16 %hi, i16 %lo, i16 %n1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i16 %s1, ptr addrspace(1) %p1, align 2
  %s2 = call i16 @llvm.fshl.i16(i16 %hi, i16 %lo, i16 %n2)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i16 %s2, ptr addrspace(1) %p2, align 2
  %s3 = call i16 @llvm.fshl.i16(i16 %hi, i16 %lo, i16 %n3)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i16 %s3, ptr addrspace(1) %p3, align 2
  %r0 = call i16 @llvm.fshl.i16(i16 %hi, i16 %hi, i16 %n0)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i16 %r0, ptr addrspace(1) %p4, align 2
  %r1 = call i16 @llvm.fshl.i16(i16 %hi, i16 %hi, i16 %n1)
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i16 %r1, ptr addrspace(1) %p5, align 2
  %r2 = call i16 @llvm.fshl.i16(i16 %hi, i16 %hi, i16 %n2)
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i16 %r2, ptr addrspace(1) %p6, align 2
  %r3 = call i16 @llvm.fshl.i16(i16 %hi, i16 %hi, i16 %n3)
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i16 %r3, ptr addrspace(1) %p7, align 2
  %vh = call <2 x i16> @air.max.u.v2i16(<2 x i16> <i16 -12817, i16 22137>, <2 x i16> zeroinitializer)
  %vl = call <2 x i16> @air.max.u.v2i16(<2 x i16> <i16 22137, i16 -12817>, <2 x i16> zeroinitializer)
  %v = call <2 x i16> @llvm.fshl.v2i16(<2 x i16> %vh, <2 x i16> %vl, <2 x i16> <i16 5, i16 15>)
  %e0 = extractelement <2 x i16> %v, i32 0
  %p8 = getelementptr i8, ptr addrspace(1) %out, i64 64
  store i16 %e0, ptr addrspace(1) %p8, align 2
  %e1 = extractelement <2 x i16> %v, i32 1
  %p9 = getelementptr i8, ptr addrspace(1) %out, i64 72
  store i16 %e1, ptr addrspace(1) %p9, align 2
  ret void
}

define void @bits_fshr_16(ptr addrspace(1) %out) {
  %hi = call i16 @air.max.u.i16(i16 -12817, i16 0)
  %lo = call i16 @air.max.u.i16(i16 22137, i16 0)
  %n0 = call i16 @air.max.u.i16(i16 0, i16 0)
  %n1 = call i16 @air.max.u.i16(i16 5, i16 0)
  %n2 = call i16 @air.max.u.i16(i16 15, i16 0)
  %n3 = call i16 @air.max.u.i16(i16 19, i16 0)
  %s0 = call i16 @llvm.fshr.i16(i16 %hi, i16 %lo, i16 %n0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i16 %s0, ptr addrspace(1) %p0, align 2
  %s1 = call i16 @llvm.fshr.i16(i16 %hi, i16 %lo, i16 %n1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i16 %s1, ptr addrspace(1) %p1, align 2
  %s2 = call i16 @llvm.fshr.i16(i16 %hi, i16 %lo, i16 %n2)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i16 %s2, ptr addrspace(1) %p2, align 2
  %s3 = call i16 @llvm.fshr.i16(i16 %hi, i16 %lo, i16 %n3)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i16 %s3, ptr addrspace(1) %p3, align 2
  %r0 = call i16 @llvm.fshr.i16(i16 %hi, i16 %hi, i16 %n0)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i16 %r0, ptr addrspace(1) %p4, align 2
  %r1 = call i16 @llvm.fshr.i16(i16 %hi, i16 %hi, i16 %n1)
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i16 %r1, ptr addrspace(1) %p5, align 2
  %r2 = call i16 @llvm.fshr.i16(i16 %hi, i16 %hi, i16 %n2)
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i16 %r2, ptr addrspace(1) %p6, align 2
  %r3 = call i16 @llvm.fshr.i16(i16 %hi, i16 %hi, i16 %n3)
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i16 %r3, ptr addrspace(1) %p7, align 2
  %vh = call <2 x i16> @air.max.u.v2i16(<2 x i16> <i16 -12817, i16 22137>, <2 x i16> zeroinitializer)
  %vl = call <2 x i16> @air.max.u.v2i16(<2 x i16> <i16 22137, i16 -12817>, <2 x i16> zeroinitializer)
  %v = call <2 x i16> @llvm.fshr.v2i16(<2 x i16> %vh, <2 x i16> %vl, <2 x i16> <i16 5, i16 15>)
  %e0 = extractelement <2 x i16> %v, i32 0
  %p8 = getelementptr i8, ptr addrspace(1) %out, i64 64
  store i16 %e0, ptr addrspace(1) %p8, align 2
  %e1 = extractelement <2 x i16> %v, i32 1
  %p9 = getelementptr i8, ptr addrspace(1) %out, i64 72
  store i16 %e1, ptr addrspace(1) %p9, align 2
  ret void
}

define void @bits_fshl_32(ptr addrspace(1) %out) {
  %hi = call i32 @air.max.u.i32(i32 -1985229329, i32 0)
  %lo = call i32 @air.max.u.i32(i32 305419897, i32 0)
  %n0 = call i32 @air.max.u.i32(i32 0, i32 0)
  %n1 = call i32 @air.max.u.i32(i32 5, i32 0)
  %n2 = call i32 @air.max.u.i32(i32 31, i32 0)
  %n3 = call i32 @air.max.u.i32(i32 35, i32 0)
  %s0 = call i32 @llvm.fshl.i32(i32 %hi, i32 %lo, i32 %n0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i32 %s0, ptr addrspace(1) %p0, align 4
  %s1 = call i32 @llvm.fshl.i32(i32 %hi, i32 %lo, i32 %n1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i32 %s1, ptr addrspace(1) %p1, align 4
  %s2 = call i32 @llvm.fshl.i32(i32 %hi, i32 %lo, i32 %n2)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i32 %s2, ptr addrspace(1) %p2, align 4
  %s3 = call i32 @llvm.fshl.i32(i32 %hi, i32 %lo, i32 %n3)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i32 %s3, ptr addrspace(1) %p3, align 4
  %r0 = call i32 @llvm.fshl.i32(i32 %hi, i32 %hi, i32 %n0)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i32 %r0, ptr addrspace(1) %p4, align 4
  %r1 = call i32 @llvm.fshl.i32(i32 %hi, i32 %hi, i32 %n1)
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i32 %r1, ptr addrspace(1) %p5, align 4
  %r2 = call i32 @llvm.fshl.i32(i32 %hi, i32 %hi, i32 %n2)
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i32 %r2, ptr addrspace(1) %p6, align 4
  %r3 = call i32 @llvm.fshl.i32(i32 %hi, i32 %hi, i32 %n3)
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i32 %r3, ptr addrspace(1) %p7, align 4
  %vh = call <2 x i32> @air.max.u.v2i32(<2 x i32> <i32 -1985229329, i32 305419897>, <2 x i32> zeroinitializer)
  %vl = call <2 x i32> @air.max.u.v2i32(<2 x i32> <i32 305419897, i32 -1985229329>, <2 x i32> zeroinitializer)
  %v = call <2 x i32> @llvm.fshl.v2i32(<2 x i32> %vh, <2 x i32> %vl, <2 x i32> <i32 5, i32 31>)
  %e0 = extractelement <2 x i32> %v, i32 0
  %p8 = getelementptr i8, ptr addrspace(1) %out, i64 64
  store i32 %e0, ptr addrspace(1) %p8, align 4
  %e1 = extractelement <2 x i32> %v, i32 1
  %p9 = getelementptr i8, ptr addrspace(1) %out, i64 72
  store i32 %e1, ptr addrspace(1) %p9, align 4
  ret void
}

define void @bits_fshr_32(ptr addrspace(1) %out) {
  %hi = call i32 @air.max.u.i32(i32 -1985229329, i32 0)
  %lo = call i32 @air.max.u.i32(i32 305419897, i32 0)
  %n0 = call i32 @air.max.u.i32(i32 0, i32 0)
  %n1 = call i32 @air.max.u.i32(i32 5, i32 0)
  %n2 = call i32 @air.max.u.i32(i32 31, i32 0)
  %n3 = call i32 @air.max.u.i32(i32 35, i32 0)
  %s0 = call i32 @llvm.fshr.i32(i32 %hi, i32 %lo, i32 %n0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i32 %s0, ptr addrspace(1) %p0, align 4
  %s1 = call i32 @llvm.fshr.i32(i32 %hi, i32 %lo, i32 %n1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i32 %s1, ptr addrspace(1) %p1, align 4
  %s2 = call i32 @llvm.fshr.i32(i32 %hi, i32 %lo, i32 %n2)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i32 %s2, ptr addrspace(1) %p2, align 4
  %s3 = call i32 @llvm.fshr.i32(i32 %hi, i32 %lo, i32 %n3)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i32 %s3, ptr addrspace(1) %p3, align 4
  %r0 = call i32 @llvm.fshr.i32(i32 %hi, i32 %hi, i32 %n0)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i32 %r0, ptr addrspace(1) %p4, align 4
  %r1 = call i32 @llvm.fshr.i32(i32 %hi, i32 %hi, i32 %n1)
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i32 %r1, ptr addrspace(1) %p5, align 4
  %r2 = call i32 @llvm.fshr.i32(i32 %hi, i32 %hi, i32 %n2)
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i32 %r2, ptr addrspace(1) %p6, align 4
  %r3 = call i32 @llvm.fshr.i32(i32 %hi, i32 %hi, i32 %n3)
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i32 %r3, ptr addrspace(1) %p7, align 4
  %vh = call <2 x i32> @air.max.u.v2i32(<2 x i32> <i32 -1985229329, i32 305419897>, <2 x i32> zeroinitializer)
  %vl = call <2 x i32> @air.max.u.v2i32(<2 x i32> <i32 305419897, i32 -1985229329>, <2 x i32> zeroinitializer)
  %v = call <2 x i32> @llvm.fshr.v2i32(<2 x i32> %vh, <2 x i32> %vl, <2 x i32> <i32 5, i32 31>)
  %e0 = extractelement <2 x i32> %v, i32 0
  %p8 = getelementptr i8, ptr addrspace(1) %out, i64 64
  store i32 %e0, ptr addrspace(1) %p8, align 4
  %e1 = extractelement <2 x i32> %v, i32 1
  %p9 = getelementptr i8, ptr addrspace(1) %out, i64 72
  store i32 %e1, ptr addrspace(1) %p9, align 4
  ret void
}

define void @bits_fshl_64(ptr addrspace(1) %out) {
  %hi = call i64 @air.max.u.i64(i64 81985529216486895, i64 0)
  %lo = call i64 @air.max.u.i64(i64 -1148986566933981575, i64 0)
  %n0 = call i64 @air.max.u.i64(i64 0, i64 0)
  %n1 = call i64 @air.max.u.i64(i64 5, i64 0)
  %n2 = call i64 @air.max.u.i64(i64 63, i64 0)
  %n3 = call i64 @air.max.u.i64(i64 67, i64 0)
  %s0 = call i64 @llvm.fshl.i64(i64 %hi, i64 %lo, i64 %n0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i64 %s0, ptr addrspace(1) %p0, align 8
  %s1 = call i64 @llvm.fshl.i64(i64 %hi, i64 %lo, i64 %n1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i64 %s1, ptr addrspace(1) %p1, align 8
  %s2 = call i64 @llvm.fshl.i64(i64 %hi, i64 %lo, i64 %n2)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i64 %s2, ptr addrspace(1) %p2, align 8
  %s3 = call i64 @llvm.fshl.i64(i64 %hi, i64 %lo, i64 %n3)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i64 %s3, ptr addrspace(1) %p3, align 8
  %r0 = call i64 @llvm.fshl.i64(i64 %hi, i64 %hi, i64 %n0)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i64 %r0, ptr addrspace(1) %p4, align 8
  %r1 = call i64 @llvm.fshl.i64(i64 %hi, i64 %hi, i64 %n1)
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i64 %r1, ptr addrspace(1) %p5, align 8
  %r2 = call i64 @llvm.fshl.i64(i64 %hi, i64 %hi, i64 %n2)
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i64 %r2, ptr addrspace(1) %p6, align 8
  %r3 = call i64 @llvm.fshl.i64(i64 %hi, i64 %hi, i64 %n3)
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i64 %r3, ptr addrspace(1) %p7, align 8
  %vh = call <2 x i64> @air.max.u.v2i64(<2 x i64> <i64 81985529216486895, i64 -1148986566933981575>, <2 x i64> zeroinitializer)
  %vl = call <2 x i64> @air.max.u.v2i64(<2 x i64> <i64 -1148986566933981575, i64 81985529216486895>, <2 x i64> zeroinitializer)
  %v = call <2 x i64> @llvm.fshl.v2i64(<2 x i64> %vh, <2 x i64> %vl, <2 x i64> <i64 5, i64 63>)
  %e0 = extractelement <2 x i64> %v, i32 0
  %p8 = getelementptr i8, ptr addrspace(1) %out, i64 64
  store i64 %e0, ptr addrspace(1) %p8, align 8
  %e1 = extractelement <2 x i64> %v, i32 1
  %p9 = getelementptr i8, ptr addrspace(1) %out, i64 72
  store i64 %e1, ptr addrspace(1) %p9, align 8
  ret void
}

define void @bits_fshr_64(ptr addrspace(1) %out) {
  %hi = call i64 @air.max.u.i64(i64 81985529216486895, i64 0)
  %lo = call i64 @air.max.u.i64(i64 -1148986566933981575, i64 0)
  %n0 = call i64 @air.max.u.i64(i64 0, i64 0)
  %n1 = call i64 @air.max.u.i64(i64 5, i64 0)
  %n2 = call i64 @air.max.u.i64(i64 63, i64 0)
  %n3 = call i64 @air.max.u.i64(i64 67, i64 0)
  %s0 = call i64 @llvm.fshr.i64(i64 %hi, i64 %lo, i64 %n0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i64 %s0, ptr addrspace(1) %p0, align 8
  %s1 = call i64 @llvm.fshr.i64(i64 %hi, i64 %lo, i64 %n1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i64 %s1, ptr addrspace(1) %p1, align 8
  %s2 = call i64 @llvm.fshr.i64(i64 %hi, i64 %lo, i64 %n2)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i64 %s2, ptr addrspace(1) %p2, align 8
  %s3 = call i64 @llvm.fshr.i64(i64 %hi, i64 %lo, i64 %n3)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i64 %s3, ptr addrspace(1) %p3, align 8
  %r0 = call i64 @llvm.fshr.i64(i64 %hi, i64 %hi, i64 %n0)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i64 %r0, ptr addrspace(1) %p4, align 8
  %r1 = call i64 @llvm.fshr.i64(i64 %hi, i64 %hi, i64 %n1)
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i64 %r1, ptr addrspace(1) %p5, align 8
  %r2 = call i64 @llvm.fshr.i64(i64 %hi, i64 %hi, i64 %n2)
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i64 %r2, ptr addrspace(1) %p6, align 8
  %r3 = call i64 @llvm.fshr.i64(i64 %hi, i64 %hi, i64 %n3)
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i64 %r3, ptr addrspace(1) %p7, align 8
  %vh = call <2 x i64> @air.max.u.v2i64(<2 x i64> <i64 81985529216486895, i64 -1148986566933981575>, <2 x i64> zeroinitializer)
  %vl = call <2 x i64> @air.max.u.v2i64(<2 x i64> <i64 -1148986566933981575, i64 81985529216486895>, <2 x i64> zeroinitializer)
  %v = call <2 x i64> @llvm.fshr.v2i64(<2 x i64> %vh, <2 x i64> %vl, <2 x i64> <i64 5, i64 63>)
  %e0 = extractelement <2 x i64> %v, i32 0
  %p8 = getelementptr i8, ptr addrspace(1) %out, i64 64
  store i64 %e0, ptr addrspace(1) %p8, align 8
  %e1 = extractelement <2 x i64> %v, i32 1
  %p9 = getelementptr i8, ptr addrspace(1) %out, i64 72
  store i64 %e1, ptr addrspace(1) %p9, align 8
  ret void
}

declare i8 @air.max.u.i8(i8, i8)
declare <2 x i8> @air.max.u.v2i8(<2 x i8>, <2 x i8>)
declare i8 @llvm.fshl.i8(i8, i8, i8)
declare <2 x i8> @llvm.fshl.v2i8(<2 x i8>, <2 x i8>, <2 x i8>)
declare i8 @llvm.fshr.i8(i8, i8, i8)
declare <2 x i8> @llvm.fshr.v2i8(<2 x i8>, <2 x i8>, <2 x i8>)
declare i16 @air.max.u.i16(i16, i16)
declare <2 x i16> @air.max.u.v2i16(<2 x i16>, <2 x i16>)
declare i16 @llvm.fshl.i16(i16, i16, i16)
declare <2 x i16> @llvm.fshl.v2i16(<2 x i16>, <2 x i16>, <2 x i16>)
declare i16 @llvm.fshr.i16(i16, i16, i16)
declare <2 x i16> @llvm.fshr.v2i16(<2 x i16>, <2 x i16>, <2 x i16>)
declare i32 @air.max.u.i32(i32, i32)
declare <2 x i32> @air.max.u.v2i32(<2 x i32>, <2 x i32>)
declare i32 @llvm.fshl.i32(i32, i32, i32)
declare <2 x i32> @llvm.fshl.v2i32(<2 x i32>, <2 x i32>, <2 x i32>)
declare i32 @llvm.fshr.i32(i32, i32, i32)
declare <2 x i32> @llvm.fshr.v2i32(<2 x i32>, <2 x i32>, <2 x i32>)
declare i64 @air.max.u.i64(i64, i64)
declare <2 x i64> @air.max.u.v2i64(<2 x i64>, <2 x i64>)
declare i64 @llvm.fshl.i64(i64, i64, i64)
declare <2 x i64> @llvm.fshl.v2i64(<2 x i64>, <2 x i64>, <2 x i64>)
declare i64 @llvm.fshr.i64(i64, i64, i64)
declare <2 x i64> @llvm.fshr.v2i64(<2 x i64>, <2 x i64>, <2 x i64>)
declare <2 x i16> @air.clz.v2i16(<2 x i16>)
declare <2 x i16> @air.ctz.v2i16(<2 x i16>)
declare <2 x i16> @air.popcount.v2i16(<2 x i16>)
declare <2 x i32> @air.clz.v2i32(<2 x i32>)
declare <2 x i32> @air.ctz.v2i32(<2 x i32>)
declare <2 x i32> @air.popcount.v2i32(<2 x i32>)
declare <2 x i64> @air.clz.v2i64(<2 x i64>)
declare <2 x i64> @air.ctz.v2i64(<2 x i64>)
declare <2 x i64> @air.popcount.v2i64(<2 x i64>)
declare <2 x i8> @air.clz.v2i8(<2 x i8>)
declare <2 x i8> @air.ctz.v2i8(<2 x i8>)
declare <2 x i8> @air.popcount.v2i8(<2 x i8>)
declare float @air.round.f32(float)
declare half @air.round.f16(half)
declare i16 @air.clz.i16(i16)
declare i16 @air.ctz.i16(i16)
declare i16 @air.popcount.i16(i16)
declare i32 @air.clz.i32(i32)
declare i32 @air.ctz.i32(i32)
declare i32 @air.popcount.i32(i32)
declare i64 @air.clz.i64(i64)
declare i64 @air.ctz.i64(i64)
declare i64 @air.popcount.i64(i64)
declare i8 @air.clz.i8(i8)
declare i8 @air.ctz.i8(i8)
declare i8 @air.popcount.i8(i8)

define void @bits_ctz_8(ptr addrspace(1) %out) {
  %r0 = call i8 @air.ctz.i8(i8 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i8 %r0, ptr addrspace(1) %p0, align 1
  %r1 = call i8 @air.ctz.i8(i8 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i8 %r1, ptr addrspace(1) %p1, align 1
  %r2 = call i8 @air.ctz.i8(i8 -128)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i8 %r2, ptr addrspace(1) %p2, align 1
  %r3 = call i8 @air.ctz.i8(i8 90)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i8 %r3, ptr addrspace(1) %p3, align 1
  %r4 = call <2 x i8> @air.ctz.v2i8(<2 x i8> <i8 0, i8 1>)
  %e4_0 = extractelement <2 x i8> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i8 %e4_0, ptr addrspace(1) %p4, align 1
  %e4_1 = extractelement <2 x i8> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i8 %e4_1, ptr addrspace(1) %p5, align 1
  %r5 = call <2 x i8> @air.ctz.v2i8(<2 x i8> <i8 -128, i8 90>)
  %e5_0 = extractelement <2 x i8> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i8 %e5_0, ptr addrspace(1) %p6, align 1
  %e5_1 = extractelement <2 x i8> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i8 %e5_1, ptr addrspace(1) %p7, align 1
  ret void
}

define void @bits_ctz_16(ptr addrspace(1) %out) {
  %r0 = call i16 @air.ctz.i16(i16 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i16 %r0, ptr addrspace(1) %p0, align 2
  %r1 = call i16 @air.ctz.i16(i16 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i16 %r1, ptr addrspace(1) %p1, align 2
  %r2 = call i16 @air.ctz.i16(i16 -32768)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i16 %r2, ptr addrspace(1) %p2, align 2
  %r3 = call i16 @air.ctz.i16(i16 23130)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i16 %r3, ptr addrspace(1) %p3, align 2
  %r4 = call <2 x i16> @air.ctz.v2i16(<2 x i16> <i16 0, i16 1>)
  %e4_0 = extractelement <2 x i16> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i16 %e4_0, ptr addrspace(1) %p4, align 2
  %e4_1 = extractelement <2 x i16> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i16 %e4_1, ptr addrspace(1) %p5, align 2
  %r5 = call <2 x i16> @air.ctz.v2i16(<2 x i16> <i16 -32768, i16 23130>)
  %e5_0 = extractelement <2 x i16> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i16 %e5_0, ptr addrspace(1) %p6, align 2
  %e5_1 = extractelement <2 x i16> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i16 %e5_1, ptr addrspace(1) %p7, align 2
  ret void
}

define void @bits_ctz_32(ptr addrspace(1) %out) {
  %r0 = call i32 @air.ctz.i32(i32 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i32 %r0, ptr addrspace(1) %p0, align 4
  %r1 = call i32 @air.ctz.i32(i32 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i32 %r1, ptr addrspace(1) %p1, align 4
  %r2 = call i32 @air.ctz.i32(i32 -2147483648)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i32 %r2, ptr addrspace(1) %p2, align 4
  %r3 = call i32 @air.ctz.i32(i32 1515870810)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i32 %r3, ptr addrspace(1) %p3, align 4
  %r4 = call <2 x i32> @air.ctz.v2i32(<2 x i32> <i32 0, i32 1>)
  %e4_0 = extractelement <2 x i32> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i32 %e4_0, ptr addrspace(1) %p4, align 4
  %e4_1 = extractelement <2 x i32> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i32 %e4_1, ptr addrspace(1) %p5, align 4
  %r5 = call <2 x i32> @air.ctz.v2i32(<2 x i32> <i32 -2147483648, i32 1515870810>)
  %e5_0 = extractelement <2 x i32> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i32 %e5_0, ptr addrspace(1) %p6, align 4
  %e5_1 = extractelement <2 x i32> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i32 %e5_1, ptr addrspace(1) %p7, align 4
  ret void
}

define void @bits_ctz_64(ptr addrspace(1) %out) {
  %r0 = call i64 @air.ctz.i64(i64 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i64 %r0, ptr addrspace(1) %p0, align 8
  %r1 = call i64 @air.ctz.i64(i64 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i64 %r1, ptr addrspace(1) %p1, align 8
  %r2 = call i64 @air.ctz.i64(i64 -9223372036854775808)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i64 %r2, ptr addrspace(1) %p2, align 8
  %r3 = call i64 @air.ctz.i64(i64 6510615555426900570)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i64 %r3, ptr addrspace(1) %p3, align 8
  %r4 = call <2 x i64> @air.ctz.v2i64(<2 x i64> <i64 0, i64 1>)
  %e4_0 = extractelement <2 x i64> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i64 %e4_0, ptr addrspace(1) %p4, align 8
  %e4_1 = extractelement <2 x i64> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i64 %e4_1, ptr addrspace(1) %p5, align 8
  %r5 = call <2 x i64> @air.ctz.v2i64(<2 x i64> <i64 -9223372036854775808, i64 6510615555426900570>)
  %e5_0 = extractelement <2 x i64> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i64 %e5_0, ptr addrspace(1) %p6, align 8
  %e5_1 = extractelement <2 x i64> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i64 %e5_1, ptr addrspace(1) %p7, align 8
  ret void
}

define void @bits_clz_8(ptr addrspace(1) %out) {
  %r0 = call i8 @air.clz.i8(i8 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i8 %r0, ptr addrspace(1) %p0, align 1
  %r1 = call i8 @air.clz.i8(i8 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i8 %r1, ptr addrspace(1) %p1, align 1
  %r2 = call i8 @air.clz.i8(i8 -128)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i8 %r2, ptr addrspace(1) %p2, align 1
  %r3 = call i8 @air.clz.i8(i8 90)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i8 %r3, ptr addrspace(1) %p3, align 1
  %r4 = call <2 x i8> @air.clz.v2i8(<2 x i8> <i8 0, i8 1>)
  %e4_0 = extractelement <2 x i8> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i8 %e4_0, ptr addrspace(1) %p4, align 1
  %e4_1 = extractelement <2 x i8> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i8 %e4_1, ptr addrspace(1) %p5, align 1
  %r5 = call <2 x i8> @air.clz.v2i8(<2 x i8> <i8 -128, i8 90>)
  %e5_0 = extractelement <2 x i8> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i8 %e5_0, ptr addrspace(1) %p6, align 1
  %e5_1 = extractelement <2 x i8> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i8 %e5_1, ptr addrspace(1) %p7, align 1
  ret void
}

define void @bits_clz_16(ptr addrspace(1) %out) {
  %r0 = call i16 @air.clz.i16(i16 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i16 %r0, ptr addrspace(1) %p0, align 2
  %r1 = call i16 @air.clz.i16(i16 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i16 %r1, ptr addrspace(1) %p1, align 2
  %r2 = call i16 @air.clz.i16(i16 -32768)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i16 %r2, ptr addrspace(1) %p2, align 2
  %r3 = call i16 @air.clz.i16(i16 23130)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i16 %r3, ptr addrspace(1) %p3, align 2
  %r4 = call <2 x i16> @air.clz.v2i16(<2 x i16> <i16 0, i16 1>)
  %e4_0 = extractelement <2 x i16> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i16 %e4_0, ptr addrspace(1) %p4, align 2
  %e4_1 = extractelement <2 x i16> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i16 %e4_1, ptr addrspace(1) %p5, align 2
  %r5 = call <2 x i16> @air.clz.v2i16(<2 x i16> <i16 -32768, i16 23130>)
  %e5_0 = extractelement <2 x i16> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i16 %e5_0, ptr addrspace(1) %p6, align 2
  %e5_1 = extractelement <2 x i16> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i16 %e5_1, ptr addrspace(1) %p7, align 2
  ret void
}

define void @bits_clz_32(ptr addrspace(1) %out) {
  %r0 = call i32 @air.clz.i32(i32 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i32 %r0, ptr addrspace(1) %p0, align 4
  %r1 = call i32 @air.clz.i32(i32 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i32 %r1, ptr addrspace(1) %p1, align 4
  %r2 = call i32 @air.clz.i32(i32 -2147483648)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i32 %r2, ptr addrspace(1) %p2, align 4
  %r3 = call i32 @air.clz.i32(i32 1515870810)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i32 %r3, ptr addrspace(1) %p3, align 4
  %r4 = call <2 x i32> @air.clz.v2i32(<2 x i32> <i32 0, i32 1>)
  %e4_0 = extractelement <2 x i32> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i32 %e4_0, ptr addrspace(1) %p4, align 4
  %e4_1 = extractelement <2 x i32> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i32 %e4_1, ptr addrspace(1) %p5, align 4
  %r5 = call <2 x i32> @air.clz.v2i32(<2 x i32> <i32 -2147483648, i32 1515870810>)
  %e5_0 = extractelement <2 x i32> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i32 %e5_0, ptr addrspace(1) %p6, align 4
  %e5_1 = extractelement <2 x i32> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i32 %e5_1, ptr addrspace(1) %p7, align 4
  ret void
}

define void @bits_clz_64(ptr addrspace(1) %out) {
  %r0 = call i64 @air.clz.i64(i64 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i64 %r0, ptr addrspace(1) %p0, align 8
  %r1 = call i64 @air.clz.i64(i64 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i64 %r1, ptr addrspace(1) %p1, align 8
  %r2 = call i64 @air.clz.i64(i64 -9223372036854775808)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i64 %r2, ptr addrspace(1) %p2, align 8
  %r3 = call i64 @air.clz.i64(i64 6510615555426900570)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i64 %r3, ptr addrspace(1) %p3, align 8
  %r4 = call <2 x i64> @air.clz.v2i64(<2 x i64> <i64 0, i64 1>)
  %e4_0 = extractelement <2 x i64> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i64 %e4_0, ptr addrspace(1) %p4, align 8
  %e4_1 = extractelement <2 x i64> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i64 %e4_1, ptr addrspace(1) %p5, align 8
  %r5 = call <2 x i64> @air.clz.v2i64(<2 x i64> <i64 -9223372036854775808, i64 6510615555426900570>)
  %e5_0 = extractelement <2 x i64> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i64 %e5_0, ptr addrspace(1) %p6, align 8
  %e5_1 = extractelement <2 x i64> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i64 %e5_1, ptr addrspace(1) %p7, align 8
  ret void
}

define void @bits_popcount_8(ptr addrspace(1) %out) {
  %r0 = call i8 @air.popcount.i8(i8 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i8 %r0, ptr addrspace(1) %p0, align 1
  %r1 = call i8 @air.popcount.i8(i8 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i8 %r1, ptr addrspace(1) %p1, align 1
  %r2 = call i8 @air.popcount.i8(i8 -128)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i8 %r2, ptr addrspace(1) %p2, align 1
  %r3 = call i8 @air.popcount.i8(i8 90)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i8 %r3, ptr addrspace(1) %p3, align 1
  %r4 = call <2 x i8> @air.popcount.v2i8(<2 x i8> <i8 0, i8 1>)
  %e4_0 = extractelement <2 x i8> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i8 %e4_0, ptr addrspace(1) %p4, align 1
  %e4_1 = extractelement <2 x i8> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i8 %e4_1, ptr addrspace(1) %p5, align 1
  %r5 = call <2 x i8> @air.popcount.v2i8(<2 x i8> <i8 -128, i8 90>)
  %e5_0 = extractelement <2 x i8> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i8 %e5_0, ptr addrspace(1) %p6, align 1
  %e5_1 = extractelement <2 x i8> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i8 %e5_1, ptr addrspace(1) %p7, align 1
  ret void
}

define void @bits_popcount_16(ptr addrspace(1) %out) {
  %r0 = call i16 @air.popcount.i16(i16 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i16 %r0, ptr addrspace(1) %p0, align 2
  %r1 = call i16 @air.popcount.i16(i16 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i16 %r1, ptr addrspace(1) %p1, align 2
  %r2 = call i16 @air.popcount.i16(i16 -32768)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i16 %r2, ptr addrspace(1) %p2, align 2
  %r3 = call i16 @air.popcount.i16(i16 23130)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i16 %r3, ptr addrspace(1) %p3, align 2
  %r4 = call <2 x i16> @air.popcount.v2i16(<2 x i16> <i16 0, i16 1>)
  %e4_0 = extractelement <2 x i16> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i16 %e4_0, ptr addrspace(1) %p4, align 2
  %e4_1 = extractelement <2 x i16> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i16 %e4_1, ptr addrspace(1) %p5, align 2
  %r5 = call <2 x i16> @air.popcount.v2i16(<2 x i16> <i16 -32768, i16 23130>)
  %e5_0 = extractelement <2 x i16> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i16 %e5_0, ptr addrspace(1) %p6, align 2
  %e5_1 = extractelement <2 x i16> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i16 %e5_1, ptr addrspace(1) %p7, align 2
  ret void
}

define void @bits_popcount_32(ptr addrspace(1) %out) {
  %r0 = call i32 @air.popcount.i32(i32 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i32 %r0, ptr addrspace(1) %p0, align 4
  %r1 = call i32 @air.popcount.i32(i32 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i32 %r1, ptr addrspace(1) %p1, align 4
  %r2 = call i32 @air.popcount.i32(i32 -2147483648)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i32 %r2, ptr addrspace(1) %p2, align 4
  %r3 = call i32 @air.popcount.i32(i32 1515870810)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i32 %r3, ptr addrspace(1) %p3, align 4
  %r4 = call <2 x i32> @air.popcount.v2i32(<2 x i32> <i32 0, i32 1>)
  %e4_0 = extractelement <2 x i32> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i32 %e4_0, ptr addrspace(1) %p4, align 4
  %e4_1 = extractelement <2 x i32> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i32 %e4_1, ptr addrspace(1) %p5, align 4
  %r5 = call <2 x i32> @air.popcount.v2i32(<2 x i32> <i32 -2147483648, i32 1515870810>)
  %e5_0 = extractelement <2 x i32> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i32 %e5_0, ptr addrspace(1) %p6, align 4
  %e5_1 = extractelement <2 x i32> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i32 %e5_1, ptr addrspace(1) %p7, align 4
  ret void
}

define void @bits_popcount_64(ptr addrspace(1) %out) {
  %r0 = call i64 @air.popcount.i64(i64 0)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store i64 %r0, ptr addrspace(1) %p0, align 8
  %r1 = call i64 @air.popcount.i64(i64 1)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store i64 %r1, ptr addrspace(1) %p1, align 8
  %r2 = call i64 @air.popcount.i64(i64 -9223372036854775808)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store i64 %r2, ptr addrspace(1) %p2, align 8
  %r3 = call i64 @air.popcount.i64(i64 6510615555426900570)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store i64 %r3, ptr addrspace(1) %p3, align 8
  %r4 = call <2 x i64> @air.popcount.v2i64(<2 x i64> <i64 0, i64 1>)
  %e4_0 = extractelement <2 x i64> %r4, i32 0
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store i64 %e4_0, ptr addrspace(1) %p4, align 8
  %e4_1 = extractelement <2 x i64> %r4, i32 1
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store i64 %e4_1, ptr addrspace(1) %p5, align 8
  %r5 = call <2 x i64> @air.popcount.v2i64(<2 x i64> <i64 -9223372036854775808, i64 6510615555426900570>)
  %e5_0 = extractelement <2 x i64> %r5, i32 0
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store i64 %e5_0, ptr addrspace(1) %p6, align 8
  %e5_1 = extractelement <2 x i64> %r5, i32 1
  %p7 = getelementptr i8, ptr addrspace(1) %out, i64 56
  store i64 %e5_1, ptr addrspace(1) %p7, align 8
  ret void
}

define void @bits_round_f32(ptr addrspace(1) %out) {
  %r0 = call float @air.round.f32(float 0x8000000000000000)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store float %r0, ptr addrspace(1) %p0, align 4
  %r1 = call float @air.round.f32(float 0xbfd0000000000000)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store float %r1, ptr addrspace(1) %p1, align 4
  %r2 = call float @air.round.f32(float 0xbfe0000000000000)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store float %r2, ptr addrspace(1) %p2, align 4
  %r3 = call float @air.round.f32(float 0x3fdfffffe0000000)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store float %r3, ptr addrspace(1) %p3, align 4
  %r4 = call float @air.round.f32(float 0x4004000000000000)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store float %r4, ptr addrspace(1) %p4, align 4
  %r5 = call float @air.round.f32(float 0xc004000000000000)
  %p5 = getelementptr i8, ptr addrspace(1) %out, i64 40
  store float %r5, ptr addrspace(1) %p5, align 4
  %r6 = call float @air.round.f32(float 0x4160000020000000)
  %p6 = getelementptr i8, ptr addrspace(1) %out, i64 48
  store float %r6, ptr addrspace(1) %p6, align 4
  ret void
}

define void @bits_round_f16(ptr addrspace(1) %out) {
  %r0 = call half @air.round.f16(half 0xH8000)
  %p0 = getelementptr i8, ptr addrspace(1) %out, i64 0
  store half %r0, ptr addrspace(1) %p0, align 2
  %r1 = call half @air.round.f16(half 0xHB400)
  %p1 = getelementptr i8, ptr addrspace(1) %out, i64 8
  store half %r1, ptr addrspace(1) %p1, align 2
  %r2 = call half @air.round.f16(half 0xHB800)
  %p2 = getelementptr i8, ptr addrspace(1) %out, i64 16
  store half %r2, ptr addrspace(1) %p2, align 2
  %r3 = call half @air.round.f16(half 0xH4100)
  %p3 = getelementptr i8, ptr addrspace(1) %out, i64 24
  store half %r3, ptr addrspace(1) %p3, align 2
  %r4 = call half @air.round.f16(half 0xHC100)
  %p4 = getelementptr i8, ptr addrspace(1) %out, i64 32
  store half %r4, ptr addrspace(1) %p4, align 2
  ret void
}

!air.kernel = !{!101, !102, !103, !104, !105, !106, !107, !108, !109, !110, !111, !112, !113, !114, !157, !161, !165, !169, !173, !177, !181, !185}

!101 = !{ptr @bits_ctz_8, !115, !116}
!115 = !{}
!116 = !{!117}
!117 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!102 = !{ptr @bits_ctz_16, !118, !119}
!118 = !{}
!119 = !{!120}
!120 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!103 = !{ptr @bits_ctz_32, !121, !122}
!121 = !{}
!122 = !{!123}
!123 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!104 = !{ptr @bits_ctz_64, !124, !125}
!124 = !{}
!125 = !{!126}
!126 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!105 = !{ptr @bits_clz_8, !127, !128}
!127 = !{}
!128 = !{!129}
!129 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!106 = !{ptr @bits_clz_16, !130, !131}
!130 = !{}
!131 = !{!132}
!132 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!107 = !{ptr @bits_clz_32, !133, !134}
!133 = !{}
!134 = !{!135}
!135 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!108 = !{ptr @bits_clz_64, !136, !137}
!136 = !{}
!137 = !{!138}
!138 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!109 = !{ptr @bits_popcount_8, !139, !140}
!139 = !{}
!140 = !{!141}
!141 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!110 = !{ptr @bits_popcount_16, !142, !143}
!142 = !{}
!143 = !{!144}
!144 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!111 = !{ptr @bits_popcount_32, !145, !146}
!145 = !{}
!146 = !{!147}
!147 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!112 = !{ptr @bits_popcount_64, !148, !149}
!148 = !{}
!149 = !{!150}
!150 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!113 = !{ptr @bits_round_f32, !151, !152}
!151 = !{}
!152 = !{!153}
!153 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!114 = !{ptr @bits_round_f16, !154, !155}
!154 = !{}
!155 = !{!156}
!156 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!157 = !{ptr @bits_fshl_8, !158, !159}
!158 = !{}
!159 = !{!160}
!160 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!161 = !{ptr @bits_fshr_8, !162, !163}
!162 = !{}
!163 = !{!164}
!164 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!165 = !{ptr @bits_fshl_16, !166, !167}
!166 = !{}
!167 = !{!168}
!168 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!169 = !{ptr @bits_fshr_16, !170, !171}
!170 = !{}
!171 = !{!172}
!172 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!173 = !{ptr @bits_fshl_32, !174, !175}
!174 = !{}
!175 = !{!176}
!176 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!177 = !{ptr @bits_fshr_32, !178, !179}
!178 = !{}
!179 = !{!180}
!180 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!181 = !{ptr @bits_fshl_64, !182, !183}
!182 = !{}
!183 = !{!184}
!184 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
!185 = !{ptr @bits_fshr_64, !186, !187}
!186 = !{}
!187 = !{!188}
!188 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4096, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 8, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"ptr"}
