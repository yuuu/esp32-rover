# frozen_string_literal: true

require "socket"
require_relative "controller"
require_relative "page"

# The browser's side: a small HTTP server for the page (page.rb) and the
# Controller's API, and, as an access point, a DNS server that answers every
# name with the rover's address. Together they make a captive portal: a phone
# that joins the access point checks for the Internet (Android's
# /generate_204, Apple's /hotspot-detect.html, ...), is redirected to the
# rover, and opens the page by itself.
#
# Both are polled from main's 10 ms loop and never wait: a socket is read
# only when select says it has something, and every answer is small enough
# for lwIP's send buffer. One request per connection (Connection: close).
#
#   web = Web.new(80, controller, "192.168.4.1")  # "" for no redirect (joining a network)
#   web.poll(t)
class Web
  MAX_CLIENTS = 4
  REQUEST_MAX = 2048 # bytes of a request kept: only its first lines matter
  CLIENT_TIMEOUT_S = 2.0

  #: (Integer, Controller, String) -> void
  def initialize(port, controller, portal_ip)
    @server = TCPServer.new("0.0.0.0", port)
    @controller = controller
    @portal_ip = portal_ip
    @clients = [] #: Array[TCPSocket]
    @bufs = [""]
    @bufs.clear
    @since = [0.0]
    @since.clear
  end

  # Accepts what connected and answers every complete request. t: seconds
  #: (Float) -> void
  def poll(t)
    while @clients.size < MAX_CLIENTS && IO.select([@server], nil, nil, 0)
      @clients << @server.accept
      @bufs << "".b
      @since << t
    end
    k = 0
    while k < @clients.size
      if serve(k, t)
        k += 1
      else
        @clients[k].close
        @clients.delete_at(k)
        @bufs.delete_at(k)
        @since.delete_at(k)
      end
    end
  end

  # Closes every connection and the server
  def close
    @clients.each(&:close)
    @clients.clear
    @bufs.clear
    @since.clear
    @server.close
  end

  private

  # Reads what client k sent; answers it once complete. Answers whether to keep it
  #: (Integer, Float) -> bool
  def serve(k, t)
    return false if t - @since[k] > CLIENT_TIMEOUT_S

    c = @clients[k]
    return true unless IO.select([c], nil, nil, 0)

    data = begin
      c.recv(512)
    rescue IOError, SystemCallError
      ""
    end
    return false if data.empty? # closed

    @bufs[k] << data if @bufs[k].bytesize < REQUEST_MAX
    return true unless @bufs[k].include?("\r\n\r\n")

    begin
      c.write(respond(@bufs[k], t))
    rescue IOError, SystemCallError
      nil
    end
    false
  end

  # The answer to a request
  #: (String, Float) -> String
  def respond(req, t)
    line_end = req.index("\r\n") || req.size
    parts = req[0, line_end].split(" ")
    return answer("400 Bad Request", "text/plain", "bad request") if parts.size < 2

    target = parts[1]
    q = target.index("?")
    path = q.nil? ? target : target[0, q]
    query = q.nil? ? "" : target[q + 1, target.size - q - 1]

    # a captive portal: whatever name the phone asked for, send it to the rover
    if @portal_ip != "" && host(req) != @portal_ip
      return "HTTP/1.1 302 Found\r\nLocation: http://#{@portal_ip}/\r\nContent-Length: 0\r\n" \
             "Cache-Control: no-store\r\nConnection: close\r\n\r\n"
    end
    return answer("200 OK", "text/html; charset=utf-8", PAGE) if path == "/"

    if path.start_with?("/api/")
      body = @controller.api(path[5, path.size - 5], query, t)
      return answer("200 OK", "application/json", body) unless body.empty?
    end
    answer("404 Not Found", "text/plain", "not found")
  end

  #: (String, String, String) -> String
  def answer(status, type, body)
    "HTTP/1.1 #{status}\r\nContent-Type: #{type}\r\nContent-Length: #{body.bytesize}\r\n" \
      "Cache-Control: no-store\r\nConnection: close\r\n\r\n#{body}"
  end

  # The request's Host, without a port, in lower case ("" if none)
  #: (String) -> String
  def host(req)
    lower = req.downcase
    i = lower.index("\r\nhost:")
    return "" if i.nil?

    i += 7
    e = lower.index("\r\n", i) || lower.size
    h = lower[i, e - i].strip
    colon = h.index(":")
    colon.nil? ? h : h[0, colon]
  end
end

# Answers every DNS question for an address (an A record) with ip, and the
# others with no record, so that a phone on the access point finds the rover
# whatever name it looks up.
class Dns
  #: (String) -> void
  def initialize(ip)
    @sock = UDPSocket.new
    @sock.bind("0.0.0.0", 53)
    o = ip.split(".")
    @ip = [o[0].to_i, o[1].to_i, o[2].to_i, o[3].to_i].pack("C4")
  end

  def poll
    while IO.select([@sock], nil, nil, 0)
      data, addr = @sock.recvfrom(512)
      a = answer(data)
      next if a.empty?

      begin
        @sock.send(a, 0, addr[3], addr[1])
      rescue IOError, SystemCallError
        nil
      end
    end
  end

  private

  # The answer to a query, or "" to drop it
  #: (String) -> String
  def answer(q)
    n = q.bytesize
    return "" if n < 17 || (q.getbyte(2) & 0x80) != 0 # too short, or not a query

    i = 12 # the first question's name: labels up to a zero byte
    while i < n && q.getbyte(i) != 0
      return "" if (q.getbyte(i) & 0xc0) != 0 # no compression in a question

      i += q.getbyte(i) + 1
    end
    return "" if i + 5 > n

    qtype = q.getbyte(i + 1) * 256 + q.getbyte(i + 2)
    count = qtype == 1 ? 1 : 0
    # the id, a response with recursion, one question, count answers
    r = q.byteslice(0, 2) + [0x8180, 1, count, 0, 0].pack("n5") + q.byteslice(12, i + 5 - 12)
    r += [0xc00c, 1, 1, 10, 4].pack("nnnNn") + @ip if count == 1
    r
  end
end
