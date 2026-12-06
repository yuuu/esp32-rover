# frozen_string_literal: true

# The benchmarks that need nothing of espinel's, in CRuby on the PC: the
# numbers to set the board's against, and a check that the matchers find
# the pose. ruby sim/host_bench.rb
require_relative "../bench"

Bench.arith
Bench.codec
Bench.matching
Bench.int_matching
