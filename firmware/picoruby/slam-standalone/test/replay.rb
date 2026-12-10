# Runs app/brain.rb and app/navigator.rb in PicoRuby (the mruby VM R2P2-ESP32
# runs them with, picoruby-slam_core on its posix port) on what sim/run.rb
# --record gave CRuby's run of the same files, and checks that every command
# comes out the same: so the Ruby the rover runs works in PicoRuby as it does
# in CRuby. test/replay.sh runs it.
#
#   picoruby test/replay.rb RECORD APP_DIR
#
# (On an R2P2 board, set $replay_args = [RECORD, APP_DIR] and require it.)
args = $replay_args || ARGV
record = args[0]
app = args[1]
# rover_config.rb and the others are found in APP_DIR as on the rover
$LOAD_PATH.unshift(app) if $LOAD_PATH
require "slam_core"
require "#{app}/rover_config"
require "#{app}/standalone_config"
require "#{app}/brain"

brain = nil
commands = 0
mismatches = 0
legs = 0
File.open(record, "r") do |f|
  while (line = f.gets)
    w = line.chomp.split(" ")
    case w[0]
    when "G"
      brain = Brain.new(FPose.new(w[1].to_f, w[2].to_f, 0.0))
    when "B"
      SlamCore.feed([w[2] || ""].pack("H*"), w[1].to_i)
    when "O"
      brain.sense(w[1].to_i, w[2].to_f, w[3].to_f, w[4].to_f, w[5] == "1")
    when "C"
      t_ms = w[1].to_i
      unless brain.command_due?(t_ms)
        puts "#{t_ms} ms: no command, CRuby gave one"
        mismatches += 1
        next
      end
      commands += 1
      if brain.v != w[2].to_f || brain.w != w[3].to_f
        mismatches += 1
        puts "#{t_ms} ms: v #{brain.v} w #{brain.w}, CRuby v #{w[2]} w #{w[3]}" if mismatches <= 10
      end
      if brain.nav.legs > legs
        legs = brain.nav.legs
        puts "leg #{legs} at #{t_ms / 1000.0} s"
      end
    end
  end
end
puts "#{commands} commands, #{mismatches} differ from CRuby's, #{legs} legs"
exit(mismatches == 0 && commands > 0 ? 0 : 1) unless $replay_args
