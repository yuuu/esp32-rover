# frozen_string_literal: true

require "socket"

module RoverSlam
  # Asks firmware/ruby/slam-standalone, over UDP, for its state, to forget
  # its route and to restart, and waits until the rover shows it did (UDP may
  # lose a packet, so each is sent again until then). bin/rover status and
  # bin/rover teach are its command line.
  #
  #   ctl = RoverControl.new("192.168.1.50")
  #   ctl.state          # => a Protocol::Odom (its flags), or nil when nothing answers
  #   ctl.forget!        # => true once the rover no longer has a route
  #   ctl.reboot!        # => the state after the restart, or nil
  class RoverControl
    RETRY_S = 0.3   # sends again this often until the rover answers
    SILENCE_S = 1.0 # a restarting rover has gone quiet this long

    def initialize(address, port: Protocol::DEFAULT_PORT)
      @sock = UDPSocket.new
      @sock.connect(address, port)
      @seq = 0
    end

    # The rover's latest ODOM (its flags tell the mode, the route and whether
    # it is shuttling), or nil if none came within timeout seconds
    def state(timeout: 3.0)
      wait_for(timeout) { |o| o } # any ODOM will do
    end

    # Forgets the route; true once the rover's flags show it has none
    def forget!(timeout: 5.0)
      !wait_for(timeout, packet: -> { Protocol.forget(seq: next_seq) }) { |o| o.flags & Protocol::FLAG_ROUTE == 0 }.nil?
    end

    # Restarts the rover and waits for it to answer again; the state it
    # came back in, or nil (no sign of the restart, or no answer after it)
    def reboot!(timeout: 60.0)
      deadline = now + timeout
      quiet_since = nil
      next_send = now
      # until the rover goes quiet: it has restarted (or lost the network)
      loop do
        return nil if now >= deadline

        if quiet_since.nil? && now >= next_send
          @sock.send(Protocol.reboot(seq: next_seq), 0)
          next_send = now + 2.0
        end
        if receive_odom(0.1)
          quiet_since = nil
        else
          quiet_since ||= now
          break if now - quiet_since >= SILENCE_S
        end
      end
      state(timeout: [deadline - now, 0.0].max)
    end

    private

    def now = Process.clock_gettime(Process::CLOCK_MONOTONIC)

    def next_seq = (@seq += 1)

    # Sends packet (a PING by default) every RETRY_S until an ODOM for which
    # the block is true comes; that ODOM, or nil after timeout seconds
    def wait_for(timeout, packet: -> { Protocol.ping(seq: next_seq) })
      deadline = now + timeout
      next_send = now
      while now < deadline
        if now >= next_send
          @sock.send(packet.call, 0)
          next_send = now + RETRY_S
        end
        o = receive_odom([next_send - now, 0.0].max)
        return o if o && yield(o)
      end
      nil
    end

    # The next ODOM within wait seconds (other packets skipped), or nil
    def receive_odom(wait)
      deadline = now + wait
      loop do
        left = deadline - now
        return nil if left <= 0 || !IO.select([@sock], nil, nil, left)

        data = @sock.recv_nonblock(2048, exception: false)
        next unless data.is_a?(String)

        pkt = Protocol.decode(data)
        return pkt if pkt.is_a?(Protocol::Odom)
      rescue Errno::ECONNREFUSED
        sleep [deadline - now, 0.0].max.clamp(0.0, 0.1) # nothing listening (restarting)
      end
    end
  end
end
