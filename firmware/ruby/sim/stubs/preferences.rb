# frozen_string_literal: true

# espinel's preferences package (NVS), kept in memory: it outlives nothing
class Preferences
  @store = {}
  class << self
    attr_reader :store
  end

  def initialize(namespace)
    @ns = namespace
  end

  def [](key) = Preferences.store["#{@ns}/#{key}"]

  def []=(key, value)
    Preferences.store["#{@ns}/#{key}"] = value
  end

  def delete(key)
    Preferences.store.delete("#{@ns}/#{key}")
  end
end
