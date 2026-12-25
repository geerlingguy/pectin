; Buffers whose argument metadata has no "air.address_space", as the iOS simulator passes them on, for
; test_address_space.c. Only the pointer types tell which kind of buffer each one is.
target datalayout = "e-p:64:64:64-i1:8:8-i8:8:8-i16:16:16-i32:32:32-i64:64:64-f32:32:32-f64:64:64-v16:16:16-v24:32:32-v32:32:32-v48:64:64-v64:64:64-v96:128:128-v128:128:128-v192:256:256-v256:256:256-v512:512:512-v1024:1024:1024-n8:16:32"
target triple = "air64_v29-apple-macosx27.2.0"

define <4 x float> @space_fragment(ptr addrspace(2) %a, ptr addrspace(1) %b) {
  %x = load <4 x float>, ptr addrspace(2) %a, align 16
  %y = load <4 x float>, ptr addrspace(1) %b, align 16
  %sum = fadd <4 x float> %x, %y
  ret <4 x float> %sum
}

define void @space_kernel(ptr addrspace(1) %out, ptr addrspace(2) %in, ptr addrspace(3) %group) {
  %x = load i32, ptr addrspace(2) %in, align 4
  store i32 %x, ptr addrspace(3) %group, align 4
  store i32 %x, ptr addrspace(1) %out, align 4
  ret void
}

; Address space 0 is no buffer.
define void @space_none(ptr %out) {
  store i32 1, ptr %out, align 4
  ret void
}

!air.fragment = !{!0}
!air.kernel = !{!1, !2}

!0 = !{ptr @space_fragment, !3, !5}
!1 = !{ptr @space_kernel, !10, !6}
!2 = !{ptr @space_none, !10, !7}
!3 = !{!4}
!4 = !{!"air.render_target", i32 0, i32 0, !"air.arg_type_name", !"float4"}
!5 = !{!8, !9}
!6 = !{!11, !12, !13}
!7 = !{!11}
!8 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 16, !"air.location_index", i32 0, i32 1, !"air.read", !"air.arg_type_size", i32 16, !"air.arg_type_align_size", i32 16, !"air.arg_type_name", !"float4"}
!9 = !{i32 1, !"air.buffer", !"air.buffer_size", i32 16, !"air.location_index", i32 1, i32 1, !"air.read", !"air.arg_type_size", i32 16, !"air.arg_type_align_size", i32 16, !"air.arg_type_name", !"float4"}
!10 = !{}
!11 = !{i32 0, !"air.buffer", !"air.buffer_size", i32 4, !"air.location_index", i32 0, i32 1, !"air.write", !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint"}
!12 = !{i32 1, !"air.buffer", !"air.buffer_size", i32 4, !"air.location_index", i32 1, i32 1, !"air.read", !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint"}
!13 = !{i32 2, !"air.buffer", !"air.buffer_size", i32 16, !"air.location_index", i32 0, i32 1, !"air.read_write", !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint"}
