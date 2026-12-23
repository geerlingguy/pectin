; Functions that read buffer addresses from an argument buffer and follow them.
target triple = "air64_v29-apple-macosx27.2.0"

%args = type { ptr addrspace(1), ptr addrspace(1), i32 }

declare i32 @air.atomic.global.add.s.i32(ptr addrspace(1), i32, i32, i32, i1)
declare { <4 x float>, i8 } @air.sample_texture_2d.v4f32(ptr addrspace(1), ptr addrspace(2), <2 x float>, i1, <2 x i32>, i1, float, float, i32)

; Position from the first buffer, or from the second when the flag is set; a null second buffer moves nothing.
define <4 x float> @pointer_vertex(ptr addrspace(2) %a, i32 %vid) {
entry:
  %p0 = load ptr addrspace(1), ptr addrspace(2) %a, align 8
  %f1 = getelementptr inbounds %args, ptr addrspace(2) %a, i64 0, i32 1
  %p1 = load ptr addrspace(1), ptr addrspace(2) %f1, align 8
  %f2 = getelementptr inbounds %args, ptr addrspace(2) %a, i64 0, i32 2
  %flag = load i32, ptr addrspace(2) %f2, align 8
  %set = icmp ne i32 %flag, 0
  %p = select i1 %set, ptr addrspace(1) %p1, ptr addrspace(1) %p0
  %i = zext i32 %vid to i64
  %at = getelementptr inbounds <4 x float>, ptr addrspace(1) %p, i64 %i
  %pos = load <4 x float>, ptr addrspace(1) %at, align 16
  %null = icmp eq ptr addrspace(1) %p1, null
  br i1 %null, label %done, label %move
move:
  %off = load <4 x float>, ptr addrspace(1) %p1, align 16
  %moved = fadd <4 x float> %pos, %off
  br label %done
done:
  %r = phi <4 x float> [ %pos, %entry ], [ %moved, %move ]
  ret <4 x float> %r
}

define <4 x float> @plain_fragment() {
  ret <4 x float> <float 1.0, float 0.0, float 0.0, float 1.0>
}

define <4 x float> @texture_fragment(ptr addrspace(2) %a, ptr addrspace(2) %s) {
  %t = load ptr addrspace(1), ptr addrspace(2) %a, align 8
  %c = call { <4 x float>, i8 } @air.sample_texture_2d.v4f32(ptr addrspace(1) %t, ptr addrspace(2) %s, <2 x float> zeroinitializer, i1 true, <2 x i32> zeroinitializer, i1 false, float 0.0, float 0.0, i32 0)
  %v = extractvalue { <4 x float>, i8 } %c, 0
  ret <4 x float> %v
}

define void @pointer_kernel(ptr addrspace(2) %a, i32 %id) {
  %p0 = load ptr addrspace(1), ptr addrspace(2) %a, align 8
  %f1 = getelementptr inbounds %args, ptr addrspace(2) %a, i64 0, i32 1
  %p1 = load ptr addrspace(1), ptr addrspace(2) %f1, align 8
  %i = zext i32 %id to i64
  %at = getelementptr inbounds i32, ptr addrspace(1) %p0, i64 %i
  store i32 %id, ptr addrspace(1) %at, align 4
  %old = call i32 @air.atomic.global.add.s.i32(ptr addrspace(1) %p1, i32 1, i32 0, i32 2, i1 true)
  ret void
}

!air.vertex = !{!0}
!air.fragment = !{!10, !13}
!air.kernel = !{!20}

!0 = !{ptr @pointer_vertex, !1, !3}
!1 = !{!2}
!2 = !{!"air.position", !"air.arg_type_name", !"float4"}
!3 = !{!4, !5}
!4 = !{i32 0, !"air.indirect_buffer", !"air.buffer_size", i32 24, !"air.location_index", i32 0, i32 1, !"air.read", !"air.address_space", i32 2, !"air.arg_type_size", i32 24, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"Args"}
!5 = !{i32 1, !"air.vertex_id", !"air.arg_type_name", !"uint"}

!10 = !{ptr @plain_fragment, !11, !12}
!11 = !{!14}
!12 = !{}
!13 = !{ptr @texture_fragment, !11, !15}
!14 = !{!"air.render_target", i32 0, i32 0, !"air.arg_type_name", !"float4"}
!15 = !{!4, !16}
!16 = !{i32 1, !"air.sampler", !"air.location_index", i32 0, i32 1, !"air.arg_type_name", !"sampler"}

!20 = !{ptr @pointer_kernel, !12, !21}
!21 = !{!4, !22}
!22 = !{i32 1, !"air.thread_position_in_grid", !"air.arg_type_name", !"uint"}
