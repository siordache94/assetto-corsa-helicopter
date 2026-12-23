-- Plans one helicopter lap from a track's AI line. Pure Lua, no ac.*; the same line always gives the same flight.
-- M.plan(text) -> flight, nil, info, or nil, reason.
--   text: contents of fast_lane.ai.
--   flight: flat array of "carX, carZ, camX, camY, camZ" (world metres), one row per 0.1 s of the planned lap, closed loop, 1-based.
--     Rows are even in time, not distance: camera.lua counts its search window in them.
--   info: { side, seconds }, for the tests.
-- Arrays inside are 0-based and periodic: index n is index 0 again.

local M = {}

local V = {
  lineSmooth = 70, lineWide = 250, swing = 0.75, hug = 10, -- flight line: AI line smoothed, swung outside the corners, held within ~10 m
  near = 75, far = 240, firm = 3, pref = 170,              -- horizontal distance to the car, metres
  effort = 10, maxAcc = 12, maxSpeed = 75,                 -- typical and highest acceleration (m/s2), top speed (m/s)
  cornering = 15,                                          -- the car's grip in corners (m/s2), for its speed along the line
  spin = 18, hold = 30, pull = 1, strength = 2,            -- calm picture (deg/s), stay with the planned timing (m), firmness of the viewing side
  height = 54, heightSmooth = 8,                           -- metres above the track, smoothed over seconds
}
local STEP_S = 0.1    -- lap step
local OPEN_GAP_M = 150 -- first and last point of the line farther apart than this: not a circuit
local abs, sqrt, floor, min, max, exp, cos, sin, atan2, pi = math.abs, math.sqrt, math.floor, math.min, math.max, math.exp, math.cos, math.sin, math.atan2, math.pi

local function round(x) return floor(x + 0.5) end

local function i32(s, o)
  local a, b, c, d = s:byte(o + 1, o + 4)
  return a + b * 256 + c * 65536 + (d < 128 and d or d - 256) * 16777216
end
local function f32(s, o)
  local a, b, c, d = s:byte(o + 1, o + 4)
  local e, m = d % 128 * 2 + floor(c / 128), c % 128 * 65536 + b * 256 + a
  if e == 255 then return 0 / 0 end
  return (d < 128 and 1 or -1) * (e == 0 and m * 2 ^ -149 or (1 + m / 8388608) * 2 ^ (e - 127))
end

-- value of ys(xs) at x, xs rising, 0..n; hint = where to start looking. Returns the value's segment and share.
local function seg(xs, n, x, k)
  if x <= xs[0] then return 0, 0 end
  if x >= xs[n] then return n - 1, 1 end
  if xs[k] > x then k = 0 end
  while xs[k + 1] <= x do k = k + 1 end
  return k, (x - xs[k]) / (xs[k + 1] - xs[k])
end
-- periodic list of n values read at place x (in steps)
local function atStep(ys, n, x)
  local i = floor(x)
  local a = ys[i % n]
  return a + (ys[(i + 1) % n] - a) * (x - i)
end

-- periodic Gaussian smoothing, sig in samples
local function gauss(x, n, sig)
  local r, w, sum = math.ceil(sig * 7), {}, 0
  for j = -r, r do w[j + r] = exp(-j * j / (2 * sig * sig)) sum = sum + w[j + r] end
  local out = {}
  for i = 0, n - 1 do
    local a, k = 0, (i - r) % n
    for j = 0, 2 * r do
      a = a + w[j] * x[k]
      k = k + 1
      if k == n then k = 0 end
    end
    out[i] = a / sum
  end
  return out
end

-- the car's lap: position, speed and distance at even time steps, from the line's corners
local function lap(text)
  if type(text) ~= 'string' or #text < 16 then return nil, 'no AI line' end
  local cnt = i32(text, 4)
  if cnt < 20 or #text < 16 + cnt * 20 then return nil, 'unreadable AI line' end
  local rx, ry, rz, rl = {}, {}, {}, { [0] = 0 }
  for i = 0, cnt - 1 do
    local o = 16 + i * 20
    rx[i], ry[i], rz[i] = f32(text, o), f32(text, o + 4), f32(text, o + 8)
  end
  rx[cnt], ry[cnt], rz[cnt] = rx[0], ry[0], rz[0]
  for i = 0, cnt - 1 do rl[i + 1] = rl[i] + sqrt((rx[i + 1] - rx[i]) ^ 2 + (rz[i + 1] - rz[i]) ^ 2) end
  local L = rl[cnt]
  if not (L > 200 and L < 1e6) then return nil, 'unreadable AI line' end
  if rl[cnt] - rl[cnt - 1] > OPEN_GAP_M then return nil, 'not a circuit' end

  local N = floor(L / 2)
  local ds, k, f = L / N, 0, 0
  local x, y, z = {}, {}, {}
  for i = 0, N - 1 do
    k, f = seg(rl, cnt, i * L / N, k)
    x[i], y[i], z[i] = rx[k] + (rx[k + 1] - rx[k]) * f, ry[k] + (ry[k + 1] - ry[k]) * f, rz[k] + (rz[k + 1] - rz[k]) * f
  end
  local qx, qz, v = gauss(x, N, 8 / ds), gauss(z, N, 8 / ds), {}
  for i = 0, N - 1 do
    local a, b = (i + 1) % N, (i - 1) % N
    local x1, z1 = (qx[a] - qx[b]) / (2 * ds), (qz[a] - qz[b]) / (2 * ds)
    local x2, z2 = (qx[a] - 2 * qx[i] + qx[b]) / ds ^ 2, (qz[a] - 2 * qz[i] + qz[b]) / ds ^ 2
    local curve = abs(x1 * z2 - z1 * x2) / max(sqrt(x1 * x1 + z1 * z1) ^ 3, 1e-6)
    v[i] = min(V.maxSpeed, sqrt(V.cornering / max(curve, 1e-5)))
  end
  for _ = 1, 2 do
    for i = 0, N - 1 do
      local u = v[(i - 1) % N]
      v[i] = min(v[i], sqrt(u * u + 2 * ds * max(9 * (1 - (u / 80) ^ 2), 0.2)))
    end
    for i = N - 1, 0, -1 do
      local u = v[(i + 1) % N]
      v[i] = min(v[i], sqrt(u * u + 2 * ds * 14))
    end
  end
  local t = { [0] = 0 }
  for i = 0, N - 1 do t[i + 1] = t[i] + ds / v[i] end
  local T = t[N]
  local n = floor(T / STEP_S)
  local c = { x = {}, y = {}, z = {}, s = {}, v = {}, n = n, T = T, dt = T / n, L = L }
  k = 0
  for i = 0, n - 1 do
    k, f = seg(t, N, i * T / n, k)
    local b = (k + 1) % N
    c.x[i], c.y[i], c.z[i] = x[k] + (x[b] - x[k]) * f, y[k] + (y[b] - y[k]) * f, z[k] + (z[b] - z[k]) * f
    c.s[i] = (k + f) * ds
  end
  c.s[n] = L -- closes the loop for lookups by distance
  return c
end

-- the car's x, z at lap distance u; k = hint
local function carAt(c, u, k)
  local f
  k, f = seg(c.s, c.n, u, k)
  local b = (k + 1) % c.n
  return c.x[k] + (c.x[b] - c.x[k]) * f, c.z[k] + (c.z[b] - c.z[k]) * f, k
end

-- AI line pushed outside its corners, a point every ~8 m
local function flightLine(c)
  local N = floor(c.L / 4)
  local ds, k, x, z = c.L / N, 0, {}, {}
  for i = 0, N - 1 do x[i], z[i], k = carAt(c, i * c.L / N, k) end
  local ax, az = gauss(x, N, V.lineSmooth / ds), gauss(z, N, V.lineSmooth / ds)
  local bx, bz = gauss(x, N, V.lineWide / ds), gauss(z, N, V.lineWide / ds)
  local l = { x = {}, z = {}, s = {}, n = 0 }
  for i = 0, N - 1, 2 do
    local j = l.n
    l.x[j], l.z[j], l.s[j] = ax[i] + V.swing * (ax[i] - bx[i]), az[i] + V.swing * (az[i] - bz[i]), i * ds
    l.n = j + 1
  end
  l.x[l.n], l.z[l.n], l.s[l.n] = l.x[0], l.z[0], c.L
  return l
end

-- direction of the track's longest axis, radians
local function longAxis(c)
  local x, z, k, mx, mz = {}, {}, 0, 0, 0
  for i = 0, 1999 do
    x[i], z[i], k = carAt(c, i * c.L / 2000, k)
    mx, mz = mx + x[i] / 2000, mz + z[i] / 2000
  end
  local re, im = 0, 0
  for i = 0, 1999 do
    local a, b = x[i] - mx, z[i] - mz
    re, im = re + a * a - b * b, im + 2 * a * b
  end
  return (atan2(im, re) / 2) % pi
end

local LEAD, K = 25, 37 -- candidate places on the flight line: -450..450 m from the car
-- Best lead/trail pattern for the lap, 1 s steps (exact, dynamic programming): turn the view as little as possible, stay on the
-- chosen side. Returns the places and the cost per step.
local function pattern(c, l, side)
  local N = round(c.T)
  local X, Z, ux, uz, node = {}, {}, {}, {}, {}
  local bx, bz = cos(side), sin(side)
  for t = 0, N - 1 do
    local g = t * c.n / N
    local px, pz = atStep(c.x, c.n, g), atStep(c.z, c.n, g)
    local gi = floor(g)
    local s = c.s[gi] + (c.s[gi + 1] - c.s[gi]) * (g - gi)
    local h = 0
    for j = 0, K - 1 do
      local i, f = seg(l.s, l.n, (s + (j - 18) * LEAD) % c.L, h)
      h = i
      local x, z = l.x[i] + (l.x[i + 1] - l.x[i]) * f, l.z[i] + (l.z[i + 1] - l.z[i]) * f
      local e = t * K + j
      local dx, dz = x - px, z - pz
      local d = sqrt(dx * dx + dz * dz) + 1
      X[e], Z[e], ux[e], uz[e] = x, z, dx / d, dz / d
      node[e] = (max(V.near - d, 0) / 15) ^ 2 + ((d - V.pref) / 100) ^ 2 - V.strength * (bx * dx + bz * dz) / d
    end
  end
  local cost, back, E = {}, {}, {}
  for a = 0, K * K - 1 do cost[a] = a % (K + 1) == 0 and 0 or 1e9 end
  local unit = pi / 9 -- 20 degrees
  for t = 0, N - 1 do
    local now, nxt = t * K, (t + 1) % N * K
    for a = 0, K - 1 do
      local ax, az = ux[now + a], uz[now + a]
      for b = 0, K - 1 do
        local cx, cz = ux[nxt + b], uz[nxt + b]
        local turn = atan2(ax * cz - az * cx, ax * cx + az * cz) / unit
        E[a * K + b] = 3 * turn * turn + 0.1 * (a - b) ^ 2 + node[nxt + b]
      end
    end
    local new, from = {}, {}
    for s = 0, K - 1 do
      for b = 0, K - 1 do
        local best, at = math.huge, 0
        for a = 0, K - 1 do
          local v = cost[s * K + a] + E[a * K + b]
          if v < best then best, at = v, a end
        end
        new[s * K + b], from[s * K + b] = best, at
      end
    end
    cost, back[t] = new, from
  end
  local s0 = 0
  for s = 1, K - 1 do if cost[s * K + s] < cost[s0 * K + s0] then s0 = s end end
  local outX, outZ, st = {}, {}, s0
  for t = N - 1, 0, -1 do
    st = back[t][s0 * K + st]
    outX[t], outZ[t] = X[t * K + st], Z[t * K + st]
  end
  return outX, outZ, N, cost[s0 * K + s0] / N
end

-- Cost of a flight x (x values 0..n-1, z values n..2n-1) and its gradient in G. w: the problem's constants and work arrays.
local function cost(x, G, w)
  local n, dt, px, pz = w.n, w.dt, w.px, w.pz
  local E = 0
  for i = 0, 2 * n - 1 do G[i] = 0 end
  local gx, gz, ux, uz, dd, ex, ez = w.gx, w.gz, w.ux, w.uz, w.dd, w.ex, w.ez
  -- effort and g limit
  local d2, a2 = dt * dt, V.effort ^ 2
  for i = 0, n - 1 do
    local a, b = i + 1 < n and i + 1 or 0, i > 0 and i - 1 or n - 1
    local ax, az = (x[a] - 2 * x[i] + x[b]) / d2, (x[a + n] - 2 * x[i + n] + x[b + n]) / d2
    local m = sqrt(ax * ax + az * az) + 1e-9
    local o = max(m - V.maxAcc, 0)
    E = E + m * m / a2 + o * o
    local q = 2 / a2 + 2 * o / m
    gx[i], gz[i] = q * ax, q * az
  end
  for i = 0, n - 1 do
    local a, b = i + 1 < n and i + 1 or 0, i > 0 and i - 1 or n - 1
    G[i], G[i + n] = G[i] + (gx[b] - 2 * gx[i] + gx[a]) / d2, G[i + n] + (gz[b] - 2 * gz[i] + gz[a]) / d2
  end
  -- top speed
  for i = 0, n - 1 do
    local a = i + 1 < n and i + 1 or 0
    local vx, vz = (x[a] - x[i]) / dt, (x[a + n] - x[i + n]) / dt
    local m = sqrt(vx * vx + vz * vz) + 1e-9
    local o = max(m - V.maxSpeed, 0) / 4
    E = E + o * o
    gx[i], gz[i] = o / 2 * vx / m, o / 2 * vz / m
  end
  for i = 0, n - 1 do
    local b = i > 0 and i - 1 or n - 1
    G[i], G[i + n] = G[i] + (gx[b] - gx[i]) / dt, G[i + n] + (gz[b] - gz[i]) / dt
  end
  -- filming distance and viewing side
  local bx, bz = w.bx, w.bz
  for i = 0, n - 1 do
    local rx, rz = x[i] - px[i], x[i + n] - pz[i]
    local d = sqrt(rx * rx + rz * rz) + 1e-6
    local u, v = rx / d, rz / d
    ux[i], uz[i], dd[i] = u, v, d
    local o, c = max(d - V.far, 0) / 40, max(V.near - d, 0) / V.firm
    local s = bx * u + bz * v
    E = E + o * o + c * c - V.pull * s
    local q = o / 20 - 2 * c / V.firm
    G[i] = G[i] + q * u - V.pull * (bx - s * u) / d
    G[i + n] = G[i + n] + q * v - V.pull * (bz - s * v) / d
  end
  -- calm picture
  local S = dt * math.rad(V.spin)
  for i = 0, n - 1 do
    local a = i + 1 < n and i + 1 or 0
    ex[i], ez[i] = (ux[a] - ux[i]) / S, (uz[a] - uz[i]) / S
    E = E + ex[i] * ex[i] + ez[i] * ez[i]
  end
  for i = 0, n - 1 do
    local b = i > 0 and i - 1 or n - 1
    local a, c = 2 * (ex[b] - ex[i]) / S, 2 * (ez[b] - ez[i]) / S
    local p = a * ux[i] + c * uz[i]
    G[i], G[i + n] = G[i] + (a - p * ux[i]) / dd[i], G[i + n] + (c - p * uz[i]) / dd[i]
  end
  -- stay near the flight line (only the part within 600 m of the car) and with the planned timing
  local lx, lz, ln, from, reach = w.line.x, w.line.z, w.line.n, w.from, w.reach
  local h2, k2 = V.hug ^ 2, V.hold ^ 2
  for i = 0, n - 1 do
    local cx, cz, best, bj = x[i], x[i + n], math.huge, 0
    local j = from[i]
    for _ = 0, reach do
      local dx, dz = cx - lx[j], cz - lz[j]
      local d = dx * dx + dz * dz
      if d < best then best, bj = d, j end
      j = j + 1
      if j == ln then j = 0 end
    end
    local kx, kz = cx - w.keep[i], cz - w.keep[i + n]
    E = E + best / h2 + (kx * kx + kz * kz) / k2
    G[i] = G[i] + 2 * (cx - lx[bj]) / h2 + 2 * kx / k2
    G[i + n] = G[i + n] + 2 * (cz - lz[bj]) / h2 + 2 * kz / k2
  end
  for i = 0, 2 * n - 1 do G[i] = G[i] * dt end
  return E * dt
end

local function dot(a, b, n)
  local s = 0
  for i = 0, n - 1 do s = s + a[i] * b[i] end
  return s
end

-- Safeguarded step of the More-Thuente line search. b = {stx, fx, gx, sty, fy, gy, brackt}; returns the next step.
local function nextStep(b, stp, f, g, lo, hi)
  local sgn = g * (b.gx / abs(b.gx))
  local new
  if f > b.fx then
    local th = 3 * (b.fx - f) / (stp - b.stx) + b.gx + g
    local s = max(abs(th), abs(b.gx), abs(g))
    local ga = s * sqrt(max(0, (th / s) ^ 2 - b.gx / s * (g / s)))
    if stp < b.stx then ga = -ga end
    local r = (ga - b.gx + th) / (ga - b.gx + ga + g)
    local cub = b.stx + r * (stp - b.stx)
    local quad = b.stx + b.gx / ((b.fx - f) / (stp - b.stx) + b.gx) / 2 * (stp - b.stx)
    new = abs(cub - b.stx) < abs(quad - b.stx) and cub or cub + (quad - cub) / 2
    b.brackt = true
  elseif sgn < 0 then
    local th = 3 * (b.fx - f) / (stp - b.stx) + b.gx + g
    local s = max(abs(th), abs(b.gx), abs(g))
    local ga = s * sqrt(max(0, (th / s) ^ 2 - b.gx / s * (g / s)))
    if stp > b.stx then ga = -ga end
    local r = (ga - g + th) / (ga - g + ga + b.gx)
    local cub, sec = stp + r * (b.stx - stp), stp + g / (g - b.gx) * (b.stx - stp)
    new = abs(cub - stp) > abs(sec - stp) and cub or sec
    b.brackt = true
  elseif abs(g) < abs(b.gx) then
    local th = 3 * (b.fx - f) / (stp - b.stx) + b.gx + g
    local s = max(abs(th), abs(b.gx), abs(g))
    local ga = s * sqrt(max(0, (th / s) ^ 2 - b.gx / s * (g / s)))
    if stp > b.stx then ga = -ga end
    local r = (ga - g + th) / (ga + (b.gx - g) + ga)
    local cub
    if r < 0 and ga ~= 0 then cub = stp + r * (b.stx - stp) else cub = stp > b.stx and hi or lo end
    local sec = stp + g / (g - b.gx) * (b.stx - stp)
    if b.brackt then
      new = abs(cub - stp) < abs(sec - stp) and cub or sec
      local lim = stp + 0.66 * (b.sty - stp)
      new = stp > b.stx and min(lim, new) or max(lim, new)
    else
      new = max(lo, min(hi, abs(cub - stp) > abs(sec - stp) and cub or sec))
    end
  elseif b.brackt then
    local th = 3 * (f - b.fy) / (b.sty - stp) + b.gy + g
    local s = max(abs(th), abs(b.gy), abs(g))
    local ga = s * sqrt(max(0, (th / s) ^ 2 - b.gy / s * (g / s)))
    if stp > b.sty then ga = -ga end
    local r = (ga - g + th) / (ga - g + ga + b.gy)
    new = stp + r * (b.sty - stp)
  else
    new = stp > b.stx and hi or lo
  end
  if f > b.fx then
    b.sty, b.fy, b.gy = stp, f, g
  else
    if sgn < 0 then b.sty, b.fy, b.gy = b.stx, b.fx, b.gx end
    b.stx, b.fx, b.gx = stp, f, g
  end
  return new
end

-- Smallest cost starting from x (changed in place), L-BFGS with 20 remembered steps. Stops like SciPy's L-BFGS-B, which tuned the values.
local function minimise(x, w)
  local n, MEM, BIG = 2 * w.n, 20, 1e10
  local G, x0, G0, d = {}, {}, {}, {}
  local S, Y, rho, al = {}, {}, {}, {}
  local f = cost(x, G, w)
  for iter = 1, 600 do
    for i = 0, n - 1 do d[i] = -G[i] end
    local m = #S
    for j = m, 1, -1 do
      local a = dot(S[j], d, n) / rho[j]
      al[j] = a
      local y = Y[j]
      for i = 0, n - 1 do d[i] = d[i] - a * y[i] end
    end
    if m > 0 then
      local q = rho[m] / dot(Y[m], Y[m], n)
      for i = 0, n - 1 do d[i] = d[i] * q end
    end
    for j = 1, m do
      local a, s = al[j] - dot(Y[j], d, n) / rho[j], S[j]
      for i = 0, n - 1 do d[i] = d[i] + a * s[i] end
    end
    local g0, f0 = dot(G, d, n), f
    if g0 >= 0 then
      if m == 0 then break end
      S, Y, rho = {}, {}, {} -- not a way down: forget the past and start again
    else
      for i = 0, n - 1 do x0[i], G0[i] = x[i], G[i] end
      local stp = iter == 1 and min(1 / sqrt(dot(d, d, n)), BIG) or 1
      local test, stage = 1e-3 * g0, 1
      local b = { stx = 0, fx = f0, gx = g0, sty = 0, fy = f0, gy = g0, brackt = false }
      local lo, hi, width, width1 = 0, 5 * stp, BIG, 2 * BIG
      local ok = false
      for _ = 1, 20 do
        for i = 0, n - 1 do x[i] = x0[i] + stp * d[i] end
        f = cost(x, G, w)
        local g, ft = dot(G, d, n), f0 + stp * test
        if stage == 1 and f <= ft and g >= 0 then stage = 2 end
        if b.brackt and (stp <= lo or stp >= hi or hi - lo <= 0.1 * hi) or f <= ft and abs(g) <= -0.9 * g0 then ok = true break end
        if stage == 1 and f <= b.fx and f > ft then
          b.fx, b.fy, b.gx, b.gy = b.fx - b.stx * test, b.fy - b.sty * test, b.gx - test, b.gy - test
          stp = nextStep(b, stp, f - stp * test, g - test, lo, hi)
          b.fx, b.fy, b.gx, b.gy = b.fx + b.stx * test, b.fy + b.sty * test, b.gx + test, b.gy + test
        else
          stp = nextStep(b, stp, f, g, lo, hi)
        end
        if b.brackt then
          if abs(b.sty - b.stx) >= 0.66 * width1 then stp = b.stx + 0.5 * (b.sty - b.stx) end
          width1, width = width, abs(b.sty - b.stx)
          lo, hi = min(b.stx, b.sty), max(b.stx, b.sty)
        else
          lo, hi = stp + 1.1 * (stp - b.stx), stp + 4 * (stp - b.stx)
        end
        stp = max(0, min(BIG, stp))
        if b.brackt and (stp <= lo or stp >= hi or hi - lo <= 0.1 * hi) then stp = b.stx end
      end
      if not ok then
        for i = 0, n - 1 do x[i], G[i] = x0[i], G0[i] end
        f = f0
        if m == 0 then break end
        S, Y, rho = {}, {}, {}
      else
        local top = 0
        for i = 0, n - 1 do top = max(top, abs(G[i])) end
        if top <= 1e-5 or f0 - f <= 2.220446049250313e-9 * max(abs(f0), abs(f), 1) then break end
        local s, y = {}, {}
        for i = 0, n - 1 do s[i], y[i] = x[i] - x0[i], G[i] - G0[i] end
        local r = dot(s, y, n)
        if r > 2.2e-16 * dot(y, y, n) then
          if m == MEM then table.remove(S, 1) table.remove(Y, 1) table.remove(rho, 1) end
          S[#S + 1], Y[#Y + 1], rho[#rho + 1] = s, y, r
        end
      end
    end
  end
  return f
end

function M.plan(text)
  local c, err = lap(text)
  text = '' -- up to 128 MB, not needed any more
  if not c then return nil, err end
  local l = flightLine(c)
  -- film from one end of the track's longest axis: the end that gives the easier flight
  local side = longAxis(c)
  local X, Z, N, J = pattern(c, l, side)
  local X2, Z2, _, J2 = pattern(c, l, side + pi)
  if J2 < J - 1e-6 then X, Z, side = X2, Z2, side + pi end

  local n = round(c.T * 2) -- smooth flight, 0.5 s steps
  local w = { n = n, dt = c.T / n, px = {}, pz = {}, from = {}, line = l, bx = cos(side), bz = sin(side), keep = {},
    gx = {}, gz = {}, ux = {}, uz = {}, dd = {}, ex = {}, ez = {} }
  local gap = c.L / l.n
  local half = min(floor(600 / gap), floor((l.n - 1) / 2))
  w.reach = 2 * half
  local x0, z0 = {}, {}
  for i = 0, n - 1 do
    local g = i * c.n / n
    local gi = floor(g)
    w.px[i], w.pz[i] = atStep(c.x, c.n, g), atStep(c.z, c.n, g)
    w.from[i] = (round((c.s[gi] + (c.s[gi + 1] - c.s[gi]) * (g - gi)) / gap) - half) % l.n
    x0[i], z0[i] = atStep(X, N, i * N / n), atStep(Z, N, i * N / n)
  end
  x0, z0 = gauss(x0, n, 1.5 / w.dt), gauss(z0, n, 1.5 / w.dt)
  local x = {}
  for i = 0, 2 * n - 1 do x[i] = i < n and x0[i] or z0[i - n] end
  for i = 0, 2 * n - 1 do w.keep[i] = x[i] end
  minimise(x, w)

  local ox, oz, fz = {}, {}, {}
  for i = 0, n - 1 do fz[i] = x[i + n] end
  for i = 0, c.n - 1 do ox[i], oz[i] = atStep(x, n, i * n / c.n), atStep(fz, n, i * n / c.n) end
  ox, oz = gauss(ox, c.n, 0.4 / c.dt), gauss(oz, c.n, 0.4 / c.dt)
  local oy, out = gauss(c.y, c.n, V.heightSmooth / c.dt), {}
  local function cm(q) return round(q * 100) / 100 end
  for i = 0, c.n - 1 do
    local o = i * 5
    out[o + 1], out[o + 2], out[o + 3], out[o + 4], out[o + 5] = cm(c.x[i]), cm(c.z[i]), cm(ox[i]), cm(oy[i] + V.height), cm(oz[i])
    if not (abs(out[o + 3]) < 1e6 and abs(out[o + 4]) < 1e6 and abs(out[o + 5]) < 1e6) then return nil, 'planning failed' end
  end
  return out, nil, { side = math.deg(side) % 360, seconds = c.T }
end

return M
