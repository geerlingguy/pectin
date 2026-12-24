; Kernels for grids that their threadgroups do not divide. Each thread stores what it is told of its place:
; out[((g.z * 64 + g.y) * 128 + g.x) * 4 + 0 .. 2] = { group, 0 }, { place in it, index in it }, { groups, count },
; where count is what the threads of its group add up to between two barriers.
;
;     kernel void once(device uint4 *out [[buffer(0)]], constant uint &rounds [[buffer(1)]],
;                      uint3 g [[thread_position_in_grid]], uint3 w [[threadgroup_position_in_grid]],
;                      uint3 l [[thread_position_in_threadgroup]], uint3 n [[threadgroups_per_grid]],
;                      uint i [[thread_index_in_threadgroup]])
;     loop: the same in each of 'rounds' rounds, the counts added up
;     plain: no barrier, count = 0
;     sizes: a barrier, and out holds threads_per_grid, threads_per_threadgroup and 0
source_filename = "partial_groups"
target triple = "air64-apple-darwin16.5.0"

@count = internal addrspace(3) global i32 undef, align 4

declare void @air.wg.barrier(i32, i32)
declare i32 @air.atomic.local.add.u.i32(ptr addrspace(3), i32, i32, i32, i1)

define void @once(ptr addrspace(1) %out, ptr addrspace(2) %rounds, <3 x i32> %g, <3 x i32> %w, <3 x i32> %l, <3 x i32> %n, i32 %i) {
  store i32 0, ptr addrspace(3) @count, align 4
  call void @air.wg.barrier(i32 2, i32 1)
  %old = call i32 @air.atomic.local.add.u.i32(ptr addrspace(3) @count, i32 1, i32 0, i32 1, i1 true)
  call void @air.wg.barrier(i32 2, i32 1)
  %sum = load i32, ptr addrspace(3) @count, align 4
  %x = extractelement <3 x i32> %g, i32 0
  %y = extractelement <3 x i32> %g, i32 1
  %z = extractelement <3 x i32> %g, i32 2
  %slice = shl i32 %z, 6
  %row = add i32 %slice, %y
  %rows = shl i32 %row, 7
  %thread = add i32 %rows, %x
  %at = shl i32 %thread, 2
  %wide = zext i32 %at to i64
  %p0 = getelementptr <4 x i32>, ptr addrspace(1) %out, i64 %wide
  %p1 = getelementptr <4 x i32>, ptr addrspace(1) %p0, i64 1
  %p2 = getelementptr <4 x i32>, ptr addrspace(1) %p0, i64 2
  %w4 = shufflevector <3 x i32> %w, <3 x i32> zeroinitializer, <4 x i32> <i32 0, i32 1, i32 2, i32 3>
  store <4 x i32> %w4, ptr addrspace(1) %p0, align 16
  %l4 = shufflevector <3 x i32> %l, <3 x i32> undef, <4 x i32> <i32 0, i32 1, i32 2, i32 undef>
  %li = insertelement <4 x i32> %l4, i32 %i, i32 3
  store <4 x i32> %li, ptr addrspace(1) %p1, align 16
  %n4 = shufflevector <3 x i32> %n, <3 x i32> undef, <4 x i32> <i32 0, i32 1, i32 2, i32 undef>
  %ns = insertelement <4 x i32> %n4, i32 %sum, i32 3
  store <4 x i32> %ns, ptr addrspace(1) %p2, align 16
  ret void
}

define void @loop(ptr addrspace(1) %out, ptr addrspace(2) %rounds, <3 x i32> %g, <3 x i32> %w, <3 x i32> %l, <3 x i32> %n, i32 %i) {
entry:
  %last = load i32, ptr addrspace(2) %rounds, align 4
  br label %round

round:
  %r = phi i32 [ 0, %entry ], [ %next, %round ]
  %before = phi i32 [ 0, %entry ], [ %sum, %round ]
  store i32 0, ptr addrspace(3) @count, align 4
  call void @air.wg.barrier(i32 2, i32 1)
  %old = call i32 @air.atomic.local.add.u.i32(ptr addrspace(3) @count, i32 1, i32 0, i32 1, i1 true)
  call void @air.wg.barrier(i32 2, i32 1)
  %now = load i32, ptr addrspace(3) @count, align 4
  call void @air.wg.barrier(i32 2, i32 1)
  %sum = add i32 %before, %now
  %next = add i32 %r, 1
  %more = icmp ult i32 %next, %last
  br i1 %more, label %round, label %done

done:
  %x = extractelement <3 x i32> %g, i32 0
  %y = extractelement <3 x i32> %g, i32 1
  %z = extractelement <3 x i32> %g, i32 2
  %slice = shl i32 %z, 6
  %row = add i32 %slice, %y
  %rows = shl i32 %row, 7
  %thread = add i32 %rows, %x
  %at = shl i32 %thread, 2
  %wide = zext i32 %at to i64
  %p0 = getelementptr <4 x i32>, ptr addrspace(1) %out, i64 %wide
  %p1 = getelementptr <4 x i32>, ptr addrspace(1) %p0, i64 1
  %p2 = getelementptr <4 x i32>, ptr addrspace(1) %p0, i64 2
  %w4 = shufflevector <3 x i32> %w, <3 x i32> zeroinitializer, <4 x i32> <i32 0, i32 1, i32 2, i32 3>
  store <4 x i32> %w4, ptr addrspace(1) %p0, align 16
  %l4 = shufflevector <3 x i32> %l, <3 x i32> undef, <4 x i32> <i32 0, i32 1, i32 2, i32 undef>
  %li = insertelement <4 x i32> %l4, i32 %i, i32 3
  store <4 x i32> %li, ptr addrspace(1) %p1, align 16
  %n4 = shufflevector <3 x i32> %n, <3 x i32> undef, <4 x i32> <i32 0, i32 1, i32 2, i32 undef>
  %ns = insertelement <4 x i32> %n4, i32 %sum, i32 3
  store <4 x i32> %ns, ptr addrspace(1) %p2, align 16
  ret void
}

define void @plain(ptr addrspace(1) %out, ptr addrspace(2) %rounds, <3 x i32> %g, <3 x i32> %w, <3 x i32> %l, <3 x i32> %n, i32 %i) {
  %x = extractelement <3 x i32> %g, i32 0
  %y = extractelement <3 x i32> %g, i32 1
  %z = extractelement <3 x i32> %g, i32 2
  %slice = shl i32 %z, 6
  %row = add i32 %slice, %y
  %rows = shl i32 %row, 7
  %thread = add i32 %rows, %x
  %at = shl i32 %thread, 2
  %wide = zext i32 %at to i64
  %p0 = getelementptr <4 x i32>, ptr addrspace(1) %out, i64 %wide
  %p1 = getelementptr <4 x i32>, ptr addrspace(1) %p0, i64 1
  %p2 = getelementptr <4 x i32>, ptr addrspace(1) %p0, i64 2
  %w4 = shufflevector <3 x i32> %w, <3 x i32> zeroinitializer, <4 x i32> <i32 0, i32 1, i32 2, i32 3>
  store <4 x i32> %w4, ptr addrspace(1) %p0, align 16
  %l4 = shufflevector <3 x i32> %l, <3 x i32> undef, <4 x i32> <i32 0, i32 1, i32 2, i32 undef>
  %li = insertelement <4 x i32> %l4, i32 %i, i32 3
  store <4 x i32> %li, ptr addrspace(1) %p1, align 16
  %n4 = shufflevector <3 x i32> %n, <3 x i32> zeroinitializer, <4 x i32> <i32 0, i32 1, i32 2, i32 3>
  store <4 x i32> %n4, ptr addrspace(1) %p2, align 16
  ret void
}

define void @sizes(ptr addrspace(1) %out, <3 x i32> %g, <3 x i32> %grid, <3 x i32> %group) {
  call void @air.wg.barrier(i32 2, i32 1)
  %x = extractelement <3 x i32> %g, i32 0
  %y = extractelement <3 x i32> %g, i32 1
  %z = extractelement <3 x i32> %g, i32 2
  %slice = shl i32 %z, 6
  %row = add i32 %slice, %y
  %rows = shl i32 %row, 7
  %thread = add i32 %rows, %x
  %at = shl i32 %thread, 2
  %wide = zext i32 %at to i64
  %p0 = getelementptr <4 x i32>, ptr addrspace(1) %out, i64 %wide
  %p1 = getelementptr <4 x i32>, ptr addrspace(1) %p0, i64 1
  %p2 = getelementptr <4 x i32>, ptr addrspace(1) %p0, i64 2
  %v0 = shufflevector <3 x i32> %grid, <3 x i32> zeroinitializer, <4 x i32> <i32 0, i32 1, i32 2, i32 3>
  store <4 x i32> %v0, ptr addrspace(1) %p0, align 16
  %v1 = shufflevector <3 x i32> %group, <3 x i32> zeroinitializer, <4 x i32> <i32 0, i32 1, i32 2, i32 3>
  store <4 x i32> %v1, ptr addrspace(1) %p1, align 16
  store <4 x i32> zeroinitializer, ptr addrspace(1) %p2, align 16
  ret void
}

!air.kernel = !{!3, !4, !5, !15}
!air.version = !{!1}
!air.language_version = !{!2}
!1 = !{i32 2, i32 5, i32 0}
!2 = !{!"Metal", i32 3, i32 0, i32 0}
!3 = !{ptr @once, !6, !7}
!4 = !{ptr @loop, !6, !7}
!5 = !{ptr @plain, !6, !7}
!6 = !{}
!7 = !{!8, !9, !10, !11, !12, !13, !14}
!8 = !{i32 0, !"air.buffer", !"air.location_index", i32 0, i32 1, !"air.read_write", !"air.address_space", i32 1, !"air.arg_type_size", i32 16, !"air.arg_type_align_size", i32 16, !"air.arg_type_name", !"uint4", !"air.arg_name", !"out"}
!9 = !{i32 1, !"air.buffer", !"air.buffer_size", i32 4, !"air.location_index", i32 1, i32 1, !"air.read", !"air.address_space", i32 2, !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint", !"air.arg_name", !"rounds"}
!10 = !{i32 2, !"air.thread_position_in_grid", !"air.arg_type_name", !"uint3", !"air.arg_name", !"g"}
!11 = !{i32 3, !"air.threadgroup_position_in_grid", !"air.arg_type_name", !"uint3", !"air.arg_name", !"w"}
!12 = !{i32 4, !"air.thread_position_in_threadgroup", !"air.arg_type_name", !"uint3", !"air.arg_name", !"l"}
!13 = !{i32 5, !"air.threadgroups_per_grid", !"air.arg_type_name", !"uint3", !"air.arg_name", !"n"}
!14 = !{i32 6, !"air.thread_index_in_threadgroup", !"air.arg_type_name", !"uint", !"air.arg_name", !"i"}
!15 = !{ptr @sizes, !6, !16}
!16 = !{!8, !17, !18, !19}
!17 = !{i32 1, !"air.thread_position_in_grid", !"air.arg_type_name", !"uint3", !"air.arg_name", !"g"}
!18 = !{i32 2, !"air.threads_per_grid", !"air.arg_type_name", !"uint3", !"air.arg_name", !"grid"}
!19 = !{i32 3, !"air.threads_per_threadgroup", !"air.arg_type_name", !"uint3", !"air.arg_name", !"group"}
