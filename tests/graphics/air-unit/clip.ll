; Exercise both clip slots, an integer vertex fetch and a variable bit selection.
target triple = "air64_v29-apple-macosx27.2.0"

declare i32 @air.extract_bits.u.i32(i32, i32, i32)

define <{ <4 x float>, [6 x float] }> @clip_vertex(<4 x float> %p, <2 x i16> %mask) {
  %word = extractelement <2 x i16> %mask, i32 0
  %offset = extractelement <2 x i16> %mask, i32 1
  %u = zext i16 %word to i32
  %v = zext i16 %offset to i32
  %bit = call i32 @air.extract_bits.u.i32(i32 %u, i32 %v, i32 1)
  %limit = uitofp i32 %bit to float
  %x = extractelement <4 x float> %p, i32 0
  %remaining = fsub float %limit, %x
  %a = insertvalue [6 x float] poison, float %x, 0
  %b = insertvalue [6 x float] %a, float %remaining, 1
  %y = extractelement <4 x float> %p, i32 1
  %z = extractelement <4 x float> %p, i32 2
  %top = fsub float %limit, %y
  %far = fsub float %limit, %z
  %c = insertvalue [6 x float] %b, float %y, 2
  %d = insertvalue [6 x float] %c, float %top, 3
  %e = insertvalue [6 x float] %d, float %z, 4
  %f = insertvalue [6 x float] %e, float %far, 5
  %pos = insertvalue <{ <4 x float>, [6 x float] }> poison, <4 x float> %p, 0
  %out = insertvalue <{ <4 x float>, [6 x float] }> %pos, [6 x float] %f, 1
  ret <{ <4 x float>, [6 x float] }> %out
}

define <4 x float> @clip_fragment() {
  ret <4 x float> <float 1.0, float 0.0, float 0.0, float 1.0>
}

; The same packed bytes are fetched into float and integer attributes.
define <4 x float> @packed_vertex(<2 x float> %xy, <2 x i16> %zw) {
  %f = uitofp <2 x i16> %zw to <2 x float>
  %p = shufflevector <2 x float> %xy, <2 x float> %f, <4 x i32> <i32 0, i32 1, i32 2, i32 3>
  ret <4 x float> %p
}

define <{ <4 x half>, float }> @depth_fragment() {
  ret <{ <4 x half>, float }> <{ <4 x half> zeroinitializer, float 0.25 }>
}

!air.vertex = !{!0, !11}
!0 = !{ptr @clip_vertex, !1, !4}
!1 = !{!2, !3}
!2 = !{!"air.position", !"air.arg_type_name", !"float4"}
!3 = !{!"air.clip_distance", !"air.clip_distance_array_size", i32 6, !"air.arg_type_name", !"float"}
!4 = !{!5, !6}
!5 = !{i32 0, !"air.vertex_input", !"air.location_index", i32 0, i32 1, !"air.arg_type_name", !"float4"}
!6 = !{i32 1, !"air.vertex_input", !"air.location_index", i32 1, i32 1, !"air.arg_type_name", !"ushort2"}
!air.fragment = !{!7, !15}
!7 = !{ptr @clip_fragment, !8, !10}
!8 = !{!9}
!9 = !{!"air.render_target", i32 0, i32 0, !"air.arg_type_name", !"float4"}
!10 = !{}
!11 = !{ptr @packed_vertex, !12, !13}
!12 = !{!2}
!13 = !{!14, !6}
!14 = !{i32 0, !"air.vertex_input", !"air.location_index", i32 0, i32 1, !"air.arg_type_name", !"float2"}
!15 = !{ptr @depth_fragment, !16, !10}
!16 = !{!17, !18}
!17 = !{!"air.render_target", i32 0, i32 0, !"air.arg_type_name", !"half4"}
!18 = !{!"air.depth", !"air.depth_qualifier", !"air.any", !"air.arg_type_name", !"float"}
