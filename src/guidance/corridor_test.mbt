///|
test "plan_corridor_waypoints plans obstacle-free waypoints via moonpath octree" {
  let nav = @octree.OctreeNav::new(
    @moonmath.Vec3::new(0.0, 0.0, 0.0),
    2.0,
    8,
    8,
    4,
  )
  nav.add_obstacle(
    @octree.Aabb3::new(
      @moonmath.Vec3::new(6.0, 0.0, 0.0),
      @moonmath.Vec3::new(8.0, 10.0, 8.0),
    ),
  )
  let wps = @guidance.plan_corridor_waypoints(
    nav,
    (1.0, 1.0, 2.0),
    (13.0, 1.0, 2.0),
    accept_radius_m=3.0,
  )
  match wps {
    Some(list) => {
      assert_true(list.length() >= 2)
      let last = list[list.length() - 1]
      assert_eq(last.x_m, 13.0)
      assert_eq(last.y_m, 1.0)
      assert_eq(last.z_m, 2.0)
      assert_eq(last.accept_radius_m, 3.0)
    }
    None => fail("expected safe flight corridor around obstacle")
  }
  // Blocked goal must return None
  let blocked = @guidance.plan_corridor_waypoints(
    nav,
    (1.0, 1.0, 2.0),
    (7.0, 5.0, 2.0),
  )
  assert_true(blocked is None)
}
