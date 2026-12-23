; A vertex function that takes the vertex amplification arguments, and a fragment function that samples a texture.
target triple = "air64_v29-apple-macosx27.2.0"

declare { <4 x float>, i8 } @air.sample_texture_2d.v4f32(ptr addrspace(1), ptr addrspace(2), <2 x float>, i1, <2 x i32>, i1, float, float, i32)

@__air_sampler_state = internal addrspace(2) constant i64 -9188470239253626797, align 8

; x is the amplification id and y the count.
define <4 x float> @amplified_vertex(i16 %id, i32 %count) {
  %x = uitofp i16 %id to float
  %y = uitofp i32 %count to float
  %p = insertelement <4 x float> <float 0.0, float 0.0, float 0.0, float 1.0>, float %x, i32 0
  %r = insertelement <4 x float> %p, float %y, i32 1
  ret <4 x float> %r
}

define <4 x float> @texture_fragment(ptr addrspace(1) %t) {
  %c = call { <4 x float>, i8 } @air.sample_texture_2d.v4f32(ptr addrspace(1) %t, ptr addrspace(2) @__air_sampler_state, <2 x float> zeroinitializer, i1 true, <2 x i32> zeroinitializer, i1 false, float 0.0, float 0.0, i32 0)
  %v = extractvalue { <4 x float>, i8 } %c, 0
  ret <4 x float> %v
}

!air.vertex = !{!0}
!air.fragment = !{!6}

!0 = !{ptr @amplified_vertex, !1, !3}
!1 = !{!2}
!2 = !{!"air.position", !"air.arg_type_name", !"float4"}
!3 = !{!4, !5}
!4 = !{i32 0, !"air.amplification_id", !"air.arg_type_name", !"ushort"}
!5 = !{i32 1, !"air.amplification_count", !"air.arg_type_name", !"uint"}
!6 = !{ptr @texture_fragment, !7, !9}
!7 = !{!8}
!8 = !{!"air.render_target", i32 0, i32 0, !"air.arg_type_name", !"float4"}
!9 = !{!10}
!10 = !{i32 0, !"air.texture", !"air.location_index", i32 0, i32 1, !"air.sample", !"air.arg_type_name", !"texture2d<float, sample>"}
