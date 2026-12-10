# frozen_string_literal: true

# Loads SlamCore (the mrbgem's C as a CRuby extension, sim/ext), building it
# into sim/ext/build first if it is not there or older than the C.
require "rbconfig"
require "fileutils"

module SlamCoreBuild
  EXT = File.expand_path("ext", __dir__)
  BUILD = File.join(EXT, "build")
  GEM = File.expand_path("../mrbgems/picoruby-slam_core", __dir__)

  def self.load
    so = File.join(BUILD, "slam_core.#{RbConfig::CONFIG["DLEXT"]}")
    sources = Dir[File.join(GEM, "{src,ports/posix,include}/*.{c,h}"), File.join(EXT, "*.{c,rb}")]
    if !File.exist?(so) || sources.any? { |f| File.mtime(f) > File.mtime(so) }
      FileUtils.mkdir_p(BUILD)
      Dir.chdir(BUILD) do
        system(RbConfig.ruby, File.join(EXT, "extconf.rb"), out: File::NULL) or abort "sim/ext: extconf.rb failed"
        system("make", "-s", out: File::NULL) or abort "sim/ext: make failed"
      end
    end
    require so
  end
end

SlamCoreBuild.load
