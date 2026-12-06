# frozen_string_literal: true

require_relative "test_helper"

# RoverControl against a stand-in for ruby-slam-standalone's link: it
# answers every packet with an ODOM carrying its flags, drops the first
# FORGET as UDP may, and goes quiet for a while on REBOOT.
class RoverControlTest < Minitest::Test
  include RoverSlam

  class FakeRover
    include RoverSlam

    attr_reader :reboots

    def initialize(flags)
      @flags = flags
      @sock = UDPSocket.new
      @sock.bind("127.0.0.1", 0)
      @forgets = 0
      @reboots = 0
      @down_until = 0.0
      @thread = Thread.new { serve }
    end

    def port = @sock.addr[1]

    def stop = @thread.kill

    private

    def now = Process.clock_gettime(Process::CLOCK_MONOTONIC)

    def serve
      loop do
        data, addr = @sock.recvfrom(64)
        next if now < @down_until # restarting: nothing heard

        case data.getbyte(1)
        when Protocol::FORGET
          @forgets += 1
          @flags &= ~Protocol::FLAG_ROUTE if @forgets > 1 # the first one is lost
        when Protocol::REBOOT
          @reboots += 1
          @down_until = now + 1.5
          next
        end
        odom = Protocol::Odom.new(t_ms: 0, x: 0.0, y: 0.0, theta: 0.0, v: 0.0, w: 0.0, flags: @flags)
        @sock.send(Protocol.odom(odom), 0, addr[3], addr[1])
      end
    end
  end

  def setup
    @rover = FakeRover.new(Protocol::FLAG_STANDALONE | Protocol::FLAG_ROUTE | Protocol::FLAG_STOPPED)
    @ctl = RoverControl.new("127.0.0.1", port: @rover.port)
  end

  def teardown = @rover.stop

  def test_state_answers_the_flags
    o = @ctl.state
    assert_equal Protocol::FLAG_STANDALONE | Protocol::FLAG_ROUTE | Protocol::FLAG_STOPPED, o.flags
  end

  def test_forget_sends_again_until_the_route_is_gone
    assert @ctl.forget!
    assert_equal 0, @ctl.state.flags & Protocol::FLAG_ROUTE
  end

  def test_reboot_waits_for_the_quiet_and_the_answer_after_it
    o = @ctl.reboot!(timeout: 10)
    refute_nil o
    assert_equal 1, @rover.reboots
  end

  def test_nothing_listening_is_no_answer
    @rover.stop
    ctl = RoverControl.new("127.0.0.1", port: @rover.port)
    @rover.instance_variable_get(:@sock).close
    assert_nil ctl.state(timeout: 0.5)
  end
end
