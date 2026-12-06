# frozen_string_literal: true

require_relative "test_helper"

class NavigationTest < Minitest::Test
  include RoverSlam

  # The sample room mapped from a few points, as if the rover had looked around
  def room_map(world = World.sample_room)
    map = GridMap.new
    [[0.0, 0.0], [1.6, 0.0], [2.3, 1.5], [0.6, 1.2]].each do |ox, oy|
      points = Array.new(720) do |i|
        a = i * Math::PI / 360
        d = world.raycast(ox, oy, a, 6.0)
        d && [ox + d * Math.cos(a), oy + d * Math.sin(a)]
      end.compact
      2.times { map.insert([ox, oy], points) }
    end
    map
  end

  def length(path) = path.each_cons(2).sum { |a, b| Math.hypot(b[0] - a[0], b[1] - a[1]) }

  # The straight line from the start to (2.3, 1.5) crosses the box in the middle of the room
  def test_plan_goes_around_the_box_clear_of_the_walls
    world = World.sample_room
    path = Planner.new.plan(room_map(world), [0.0, 0.0], [2.3, 1.5])
    refute_nil path
    assert_equal [0.0, 0.0], path.first
    assert_equal [2.3, 1.5], path.last
    path.each { |x, y| assert_operator world.distance(x, y), :>, Config::ROBOT_RADIUS_M, "(#{x}, #{y})" }
    assert_operator length(path), :>, Math.hypot(2.3, 1.5) + 0.1
  end

  def test_plan_avoids_extra_obstacles
    map = room_map
    free = Planner.new.plan(map, [0.0, 0.0], [1.6, 0.0])
    assert_in_delta 1.6, length(free), 0.15
    wall = (-10..10).map { |k| [0.8, -0.3 + k * 0.03] } # 60 cm across the straight line
    around = Planner.new.plan(map, [0.0, 0.0], [1.6, 0.0], obstacles: wall)
    refute_nil around
    around.each do |x, y|
      gap = wall.map { |wx, wy| Math.hypot(x - wx, y - wy) }.min
      assert_operator gap, :>, Config::ROBOT_RADIUS_M, "(#{x}, #{y}) runs into it"
    end
  end

  # A wall 3 m across between the start and the goal: the way around it is farther than
  # near_m from both, so only the search of the whole map finds it
  def test_plan_searches_the_whole_map_when_the_way_is_far_around
    map = GridMap.new
    wall = (-50..50).map { |k| [0.8, k * 0.03] }
    2.times { map.insert([0.0, 0.0], wall) }
    path = Planner.new(near_m: 0.5).plan(map, [0.0, 0.0], [1.6, 0.0])
    refute_nil path
    assert_operator path.map(&:last).map(&:abs).max, :>, 1.5
  end

  def test_no_plan_to_a_goal_in_a_wall_or_boxed_in
    map = room_map
    assert_nil Planner.new.plan(map, [0.0, 0.0], [1.25, 0.6])
    ring = Array.new(90) { |i| [1.6 + 0.25 * Math.cos(i * Math::PI / 45), 0.25 * Math.sin(i * Math::PI / 45)] }
    assert_nil Planner.new.plan(map, [0.0, 0.0], [1.6, 0.0], obstacles: ring)
  end

  def navigator(goal)
    nav = Navigator.new
    nav.start = Pose.zero
    nav.goal = goal
    nav.go!
    nav
  end

  def test_stops_for_something_close_ahead
    nav = navigator(Pose.new(1.6, 0.0, 0.0))
    v, = nav.update(Pose.zero, [], room_map, 0.0)
    assert_operator v, :>, 0.0
    assert_equal :driving, nav.state
    assert_equal [0.0, 0.0], nav.update(Pose.zero, [[0.2, 0.0]], room_map, 0.1)
    assert_equal :blocked, nav.state
  end

  def test_turns_on_the_spot_toward_a_target_behind
    nav = navigator(Pose.new(-0.5, 0.0, 0.0))
    nav.start = Pose.new(0.5, 0.0, 0.0) # the goal is the farther one
    v, w = nav.update(Pose.zero, [], room_map, 0.0)
    assert_equal 0.0, v
    assert_operator w.abs, :>=, Navigator::MIN_TURN_RATE
  end

  def test_shuttles_after_arriving
    nav = navigator(Pose.new(1.0, 0.0, 0.0))
    map = room_map
    nav.update(Pose.zero, [], map, 0.0) # sets off for the goal, the farther one
    assert_same nav.goal, nav.target
    assert_equal [0.0, 0.0], nav.update(Pose.new(0.98, 0.0, 0.0), [], map, 5.0)
    assert_equal 1, nav.legs
    assert_equal :dwell, nav.state
    nav.update(Pose.new(0.98, 0.0, 0.0), [], map, 5.0 + Navigator::DWELL_S + 0.1)
    assert_same nav.start, nav.target
  end

  def test_home_drives_back_turns_to_the_heading_and_stays
    nav = Navigator.new
    map = room_map
    home = Pose.new(0.0, 0.0, Math::PI / 2)
    nav.home!(home)
    v, = nav.update(Pose.new(1.0, 0.0, Math::PI), [], map, 0.0)
    assert_operator v, :>, 0.0
    assert_same home, nav.target
    # there, facing the other way: turns on the spot, never dwells or turns back
    v, w = nav.update(Pose.new(0.02, 0.0, 0.0), [], map, 5.0)
    assert_equal 0.0, v
    assert_operator w, :>, 0.0
    assert_equal :aligning, nav.state
    refute nav.home?
    assert_equal [0.0, 0.0], nav.update(Pose.new(0.02, 0.0, Math::PI / 2 - 0.01), [], map, 6.0)
    assert nav.home?
    assert_equal [0.0, 0.0], nav.update(Pose.new(0.02, 0.0, Math::PI / 2 - 0.01), [], map, 20.0)
    assert_equal 0, nav.legs
  end
end
