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

define <4 x float> @plain_vertex() {
  ret <4 x float> zeroinitializer
}

define <4 x float> @plain_fragment() {
  ret <4 x float> <float 1.0, float 0.0, float 0.0, float 1.0>
}

%tex = type { ptr addrspace(1) }
%wrapped = type { %tex }
%material = type { <4 x float>, float, %struct.sampler, %wrapped, [2 x %tex] }
%struct.sampler = type { ptr addrspace(2) }
%builtin = type { ptr addrspace(2), ptr addrspace(2) }

; Two textures and a sampler, at 24, 32 and 48, the second texture beside a direct one at slot 0. The buffer's
; pointer goes through a struct on the stack, as in VFX's shaders.
define <4 x float> @texture_fragment(ptr addrspace(2) %a, ptr addrspace(1) %direct) {
  %stack = alloca %builtin, align 8
  store ptr addrspace(2) %a, ptr %stack, align 8
  %m = load ptr addrspace(2), ptr %stack, align 8
  %tint = load <4 x float>, ptr addrspace(2) %m, align 16
  %fs = getelementptr inbounds %material, ptr addrspace(2) %m, i64 0, i32 2, i32 0
  %s = load ptr addrspace(2), ptr addrspace(2) %fs, align 8
  %f0 = getelementptr inbounds %material, ptr addrspace(2) %m, i64 0, i32 3, i32 0, i32 0
  %t0 = load ptr addrspace(1), ptr addrspace(2) %f0, align 8
  %f1 = getelementptr inbounds %material, ptr addrspace(2) %m, i64 0, i32 4, i64 1, i32 0
  %t1 = load ptr addrspace(1), ptr addrspace(2) %f1, align 8
  %c0 = call { <4 x float>, i8 } @air.sample_texture_2d.v4f32(ptr addrspace(1) %t0, ptr addrspace(2) %s, <2 x float> zeroinitializer, i1 true, <2 x i32> zeroinitializer, i1 false, float 0.0, float 0.0, i32 0)
  %c1 = call { <4 x float>, i8 } @air.sample_texture_2d.v4f32(ptr addrspace(1) %t1, ptr addrspace(2) %s, <2 x float> zeroinitializer, i1 true, <2 x i32> zeroinitializer, i1 false, float 0.0, float 0.0, i32 0)
  %c2 = call { <4 x float>, i8 } @air.sample_texture_2d.v4f32(ptr addrspace(1) %direct, ptr addrspace(2) %s, <2 x float> zeroinitializer, i1 true, <2 x i32> zeroinitializer, i1 false, float 0.0, float 0.0, i32 0)
  %v0 = extractvalue { <4 x float>, i8 } %c0, 0
  %v1 = extractvalue { <4 x float>, i8 } %c1, 0
  %v2 = extractvalue { <4 x float>, i8 } %c2, 0
  %x = fadd <4 x float> %v0, %v1
  %y = fadd <4 x float> %x, %v2
  %r = fmul <4 x float> %y, %tint
  ret <4 x float> %r
}

; Which texture is read depends on the draw: refused.
define <4 x float> @indexed_fragment(ptr addrspace(2) %a, ptr addrspace(2) %n) {
  %i = load i32, ptr addrspace(2) %n, align 4
  %k = zext i32 %i to i64
  %f = getelementptr inbounds %tex, ptr addrspace(2) %a, i64 %k, i32 0
  %t = load ptr addrspace(1), ptr addrspace(2) %f, align 8
  %c = call { <4 x float>, i8 } @air.sample_texture_2d.v4f32(ptr addrspace(1) %t, ptr addrspace(2) @__air_sampler_state, <2 x float> zeroinitializer, i1 true, <2 x i32> zeroinitializer, i1 false, float 0.0, float 0.0, i32 0)
  %v = extractvalue { <4 x float>, i8 } %c, 0
  ret <4 x float> %v
}

@__air_sampler_state = internal addrspace(2) constant i64 -9188470239253626797, align 8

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

!air.vertex = !{!0, !6}
!air.fragment = !{!10, !13, !17}
!air.kernel = !{!20}

!0 = !{ptr @pointer_vertex, !1, !3}
!1 = !{!2}
!2 = !{!"air.position", !"air.arg_type_name", !"float4"}
!3 = !{!4, !5}
!4 = !{i32 0, !"air.indirect_buffer", !"air.buffer_size", i32 24, !"air.location_index", i32 0, i32 1, !"air.read", !"air.address_space", i32 2, !"air.arg_type_size", i32 24, !"air.arg_type_align_size", i32 8, !"air.arg_type_name", !"Args"}
!5 = !{i32 1, !"air.vertex_id", !"air.arg_type_name", !"uint"}
!6 = !{ptr @plain_vertex, !1, !12}

!10 = !{ptr @plain_fragment, !11, !12}
!11 = !{!14}
!12 = !{}
!13 = !{ptr @texture_fragment, !11, !15}
!14 = !{!"air.render_target", i32 0, i32 0, !"air.arg_type_name", !"float4"}
!15 = !{!30, !16}
!16 = !{i32 1, !"air.texture", !"air.location_index", i32 0, i32 1, !"air.sample", !"air.arg_type_name", !"texture2d<float, sample>"}
!17 = !{ptr @indexed_fragment, !11, !18}
!18 = !{!30, !19}
!19 = !{i32 1, !"air.buffer", !"air.buffer_size", i32 4, !"air.location_index", i32 1, i32 1, !"air.read", !"air.address_space", i32 2, !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint"}

!30 = !{i32 0, !"air.indirect_buffer", !"air.buffer_size", i32 64, !"air.location_index", i32 2, i32 1, !"air.read", !"air.address_space", i32 2, !"air.struct_type_info", !31, !"air.arg_type_size", i32 64, !"air.arg_type_align_size", i32 16, !"air.arg_type_name", !"Material", !"air.arg_name", !"material"}
!31 = !{i32 0, i32 16, i32 0, !"float4", !"tint", !"air.indirect_argument", !32, i32 16, i32 4, i32 0, !"float", !"scale", !"air.indirect_argument", !33, i32 24, i32 8, i32 0, !"sampler", !"textureSampler", !"air.indirect_argument", !34, !"air.struct_type_info", !35, i32 32, i32 8, i32 0, !"wrapper", !"texture", !"air.indirect_argument", i32 201, i32 40, i32 8, i32 0, !"float", !"weights", !"air.indirect_argument", !37, i32 48, i32 8, i32 0, !"Light", !"lights", !"air.indirect_argument", !38}
!32 = !{i32 0, !"air.indirect_constant", !"air.location_index", i32 0, i32 1, !"air.arg_type_name", !"float4", !"air.arg_name", !"tint"}
!33 = !{i32 1, !"air.indirect_constant", !"air.location_index", i32 1, i32 1, !"air.arg_type_name", !"float", !"air.arg_name", !"scale"}
!34 = !{i32 2, !"air.sampler", !"air.location_index", i32 200, i32 1, !"air.arg_type_name", !"sampler", !"air.arg_name", !"textureSampler"}
!35 = !{i32 0, i32 8, i32 0, !"texture2d<float, sample>", !"storage", !"air.indirect_argument", !36}
!36 = !{i32 0, !"air.texture", !"air.location_index", i32 0, i32 3, !"air.sample", !"air.arg_type_name", !"texture2d<float, sample>", !"air.arg_name", !"storage"}

!37 = !{i32 3, !"air.buffer", !"air.location_index", i32 300, i32 1, !"air.read_write", !"air.address_space", i32 1, !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"float", !"air.arg_name", !"weights"}
!38 = !{i32 4, !"air.buffer", !"air.location_index", i32 301, i32 1, !"air.read", !"air.address_space", i32 2, !"air.struct_type_info", !39, !"air.arg_type_size", i32 16, !"air.arg_type_align_size", i32 16, !"air.arg_type_name", !"Light", !"air.arg_name", !"lights"}
!39 = !{i32 0, i32 16, i32 0, !"float4", !"color"}

!20 = !{ptr @pointer_kernel, !12, !21}
!21 = !{!4, !22}
!22 = !{i32 1, !"air.thread_position_in_grid", !"air.arg_type_name", !"uint"}
