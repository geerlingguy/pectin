; Kernels that store [[threads_per_grid]], for test_grid.c.
target datalayout = "e-p:64:64:64-i1:8:8-i8:8:8-i16:16:16-i32:32:32-i64:64:64-f32:32:32-f64:64:64-v16:16:16-v24:32:32-v32:32:32-v48:64:64-v64:64:64-v96:128:128-v128:128:128-v192:256:256-v256:256:256-v512:512:512-v1024:1024:1024-n8:16:32"
target triple = "air64_v29-apple-macosx27.2.0"

define void @grid_uint3(ptr addrspace(1) %out, <3 x i32> %n) {
  %x = extractelement <3 x i32> %n, i32 0
  store i32 %x, ptr addrspace(1) %out, align 4
  %y = extractelement <3 x i32> %n, i32 1
  %p1 = getelementptr i32, ptr addrspace(1) %out, i64 1
  store i32 %y, ptr addrspace(1) %p1, align 4
  %z = extractelement <3 x i32> %n, i32 2
  %p2 = getelementptr i32, ptr addrspace(1) %out, i64 2
  store i32 %z, ptr addrspace(1) %p2, align 4
  ret void
}

define void @grid_uint(ptr addrspace(1) %out, i32 %n) {
  store i32 %n, ptr addrspace(1) %out, align 4
  ret void
}

define void @grid_ushort2(ptr addrspace(1) %out, <2 x i16> %n) {
  %x = extractelement <2 x i16> %n, i32 0
  store i16 %x, ptr addrspace(1) %out, align 2
  %y = extractelement <2 x i16> %n, i32 1
  %p1 = getelementptr i16, ptr addrspace(1) %out, i64 1
  store i16 %y, ptr addrspace(1) %p1, align 2
  ret void
}

!air.kernel = !{!0, !1, !2}

!0 = !{ptr @grid_uint3, !3, !4}
!1 = !{ptr @grid_uint, !3, !5}
!2 = !{ptr @grid_ushort2, !3, !6}
!3 = !{}
!4 = !{!7, !8}
!5 = !{!7, !9}
!6 = !{!7, !10}
!7 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4, !"air.location_index", i32 0, i32 1, !"air.write", !"air.address_space", i32 1, !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint", !"air.arg_name", !"out"}
!8 = !{i32 1, !"air.threads_per_grid", !"air.arg_type_name", !"uint3", !"air.arg_name", !"n"}
!9 = !{i32 1, !"air.threads_per_grid", !"air.arg_type_name", !"uint", !"air.arg_name", !"n"}
!10 = !{i32 1, !"air.threads_per_grid", !"air.arg_type_name", !"ushort2", !"air.arg_name", !"n"}
