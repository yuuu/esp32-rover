# frozen_string_literal: true

module DriveTuning
  # The rover's controller parameters, by index: firmware/ruby/drive-tuning/tunable_drive.rb's.
  # Keep the two the same. Wheels: lf lb rf rb are left forward, left back, right forward, right back.
  module Params
    NAMES = %w[
      kp ki i_limit lpf full_speed linear_accel angular_accel max_speed max_turn breakaway_ratio flip
      linear_scale rotation_scale
      f_turn_lf f_turn_lb f_turn_rf f_turn_rb
      f_straight_lf f_straight_lb f_straight_rf f_straight_rb
      f_breakaway_lf f_breakaway_lb f_breakaway_rf f_breakaway_rb
    ].freeze
    DEFAULTS = [1.5, 6.0, 0.1, 0.3, 0.60, 0.5, 6.0, 0.3, 2.5, 0.3, 0.0, 1.0, 1.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0].freeze
    # four at once: f_turn=0.1 sets f_turn_lf, _lb, _rf and _rb
    GROUPS = %w[f_turn f_straight f_breakaway].freeze

    module_function

    def index(name) = NAMES.index(name) || raise(ArgumentError, "no parameter #{name} (bin/tune params lists them)")

    # "name=value" (or a GROUPS name for all four wheels) as {index => value}
    def parse(assignments)
      assignments.each_with_object({}) do |a, h|
        name, value = a.split("=", 2)
        raise ArgumentError, "#{a}: give name=value" if value.nil?

        names = GROUPS.include?(name) ? %w[lf lb rf rb].map { "#{name}_#{_1}" } : [name]
        names.each { |n| h[index(n)] = Float(value) }
      end
    end
  end
end
