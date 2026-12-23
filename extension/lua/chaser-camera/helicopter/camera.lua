-- TV helicopter: flies one planned lap around the track. The car's place on the AI line picks the helicopter's place on its path, so the
-- same place on track always gives the same shot, live or in a replay.
local planner = require('planner')

local ZOOM_A, ZOOM_B, ZOOM = 30, 0.9, math.exp(-0.55)
local ASPECT = 9 / 16 -- the lens is planned as horizontal for a 16:9 picture; AC wants the vertical angle
local WINDOW = 40     -- flight rows (0.1 s each) searched each side of the last place
local LOST_M = 80     -- farther than this from the line near the last place: search the whole lap
local SMOOTH_S = 0.25 -- hides the small steps of a car that leaves the line
local JUMP_M = 40     -- the car or the target moves more than this in one frame: replay jump, search the lap again or cut
-- Switching to another car glides when that car is close to the picture, and cuts otherwise:
local GLIDE_DEG = 30  -- at most this far from the middle of the picture (its edge is at about 10)
local GLIDE_M = 250   -- the helicopter has at most this far to go
local GLIDE_MIN_S, GLIDE_MAX_S, GLIDE_PER_SQRT_M = 1, 4, 0.25 -- glide time grows with the square root of that distance
-- The camera aims halfway between the filmed car and its nearest neighbour:
local PAIR_M = 20      -- the neighbour is closer than this
local PAIR_KEEP = 0.8  -- the current neighbour counts as this much closer, so it stays until 25 m and two rivals do not flicker
local PAIR_KMH = 20    -- slower neighbours (stopped, crashed) do not count
local PAIR_S = 1       -- time to ease over to a new neighbour, or back to the car alone
local PAIR_KEEP_M = PAIR_M / PAIR_KEEP
local AIM_UP = 0.5     -- metres above the car's position

local line, n = {}, 0 -- the flight, see planner.lua
local problem -- why there is no flight
-- Runs when the script loads, which is during the loading screen.
local function planFlight()
  local started = os.preciseClock()
  local ok, flight, reason = pcall(planner.plan, io.load(ac.getFolder(ac.FolderID.CurrentTrackLayout) .. '/ai/fast_lane.ai'))
  if ok and flight then
    line, n, problem = flight, #flight / 5, nil
    ac.log(string.format('[Helicopter] %s: flight planned, %d steps, %.2f s', ac.getTrackFullID(), n, os.preciseClock() - started))
  else
    problem = ok and tostring(reason) or 'planning failed, see the log'
    ac.log(string.format('[Helicopter] %s: no flight: %s', ac.getTrackFullID(), ok and problem or tostring(flight)))
  end
end
planFlight()

local GLIDE_COS = math.cos(math.rad(GLIDE_DEG))
-- A shot: the helicopter's place and aim for one car. last = the car's line step; t* = target; x, y, z = smoothed place;
-- c* = where the car was; pair = its neighbour (-1 none); h* = aim minus the car's own, w* = the same when the neighbour last changed,
-- mix = how far the aim has eased from there; a* = the aim.
local function newShot() return { car = -1, last = nil, x = 0, y = 0, z = 0, tx = nil, ty = 0, tz = 0, cx = 0, cz = 0,
  pair = -1, mix = 1, hx = 0, hy = 0, hz = 0, wx = 0, wy = 0, wz = 0, ax = 0, ay = 0, az = 0 } end
local to, from = newShot(), newShot() -- the car being filmed, and the one a glide comes from
local glide, glideS = 1, 1            -- share of the glide done (1 = none), its length in seconds
-- Place (1-3) and aim (4-6) on screen minus those of the filmed car's own shot, and how fast that changes. A glide starts from these, so
-- switching again in the middle of one keeps the motion going.
local off, rate = { 0, 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0, 0 }
local off0, rate0 = { 0, 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0, 0 } -- the same when the glide began
local CARRY_S = 0.5 -- the carried motion fades over this time
local cx, cy, cz, ax, ay, az = 0, 0, 0, 0, 0, 0 -- place and aim on screen
local lastFrame = -1
local told = false -- the player knows that there is no flight
local pos, dir, up = vec3(), vec3(), vec3(0, 1, 0)

-- nearest place on the line for steps first..final: step index, share of the step, squared distance
local function nearest(px, pz, first, final)
  local bi, bf, bd = 0, 0, math.huge
  for k = first, final do
    local i = k % n
    local a, b = i * 5, (i + 1) % n * 5
    local sx, sz = line[a + 1], line[a + 2]
    local ex, ez = line[b + 1] - sx, line[b + 2] - sz
    local f = math.min(math.max(((px - sx) * ex + (pz - sz) * ez) / math.max(ex * ex + ez * ez, 1e-6), 0), 1)
    local dx, dz = sx + ex * f - px, sz + ez * f - pz
    local d = dx * dx + dz * dz
    if d < bd then bi, bf, bd = i, f, d end
  end
  return bi, bf, bd
end

-- smooth curve through the helicopter's steps (Catmull-Rom), column 3..5
local function path(i, f, col)
  local a, b = line[(i - 1) % n * 5 + col], line[i * 5 + col]
  local c, d = line[(i + 1) % n * 5 + col], line[(i + 2) % n * 5 + col]
  return b + 0.5 * f * (c - a + f * (2 * a - 5 * b + 4 * c - d + f * (3 * (b - c) + d - a)))
end

-- moves a shot along with its car; returns true when it had to jump
local function follow(s, p, dt)
  if (p.x - s.cx) ^ 2 + (p.z - s.cz) ^ 2 > JUMP_M * JUMP_M then s.last = nil end -- else a jump to a stretch close by goes unnoticed
  s.cx, s.cz = p.x, p.z
  local i, f, d
  if s.last then i, f, d = nearest(p.x, p.z, s.last - WINDOW, s.last + WINDOW) end
  if not s.last or d > LOST_M * LOST_M then i, f = nearest(p.x, p.z, 0, n - 1) end
  s.last = i
  local nx, ny, nz = path(i, f, 3), path(i, f, 4), path(i, f, 5)
  local cut = not s.tx or (nx - s.tx) ^ 2 + (ny - s.ty) ^ 2 + (nz - s.tz) ^ 2 > JUMP_M * JUMP_M
  local k = cut and 1 or 1 - math.exp(-dt / SMOOTH_S)
  s.tx, s.ty, s.tz = nx, ny, nz
  s.x, s.y, s.z = s.x + (nx - s.x) * k, s.y + (ny - s.y) * k, s.z + (nz - s.z) * k
  return cut
end

local function carPos(index)
  local c = ac.getCar(index)
  return c and c.position
end

-- squared distance from p to car i if it can share the picture; speed = whether it has to be moving
local function reach(i, p, speed)
  local c = ac.getCar(i)
  if not c or not c.isActive or c.isInPitlane or speed and c.speedKmh < PAIR_KMH then return math.huge end
  local q = c.position
  return (q.x - p.x) ^ 2 + (q.y - p.y) ^ 2 + (q.z - p.z) ^ 2
end

-- the neighbour of the shot's car, or -1
local function neighbour(s, p, speed)
  local best, found = PAIR_M * PAIR_M, -1
  for i = 0, sim.carsCount - 1 do
    if i ~= s.car then
      local d = reach(i, p, speed)
      if i == s.pair then d = d * PAIR_KEEP * PAIR_KEEP end
      if d < best then best, found = d, i end
    end
  end
  return found
end

-- works out where a shot aims; fresh = choose the neighbour at once, without easing
local function aim(s, p, step, fresh)
  local live = sim.dt > 0 -- a paused replay may report no speed
  if fresh then
    s.pair, s.mix = -1, 1
    s.pair = neighbour(s, p, live)
  else
    s.mix = math.min(s.mix + step / PAIR_S, 1)
    local lost = s.pair >= 0 and reach(s.pair, p, false) > PAIR_KEEP_M * PAIR_KEEP_M
    if lost or live and s.mix == 1 then
      local found = neighbour(s, p, live)
      if found ~= s.pair then -- ease from the aim as it is: the old neighbour may be far behind, or gone
        s.pair, s.mix, s.wx, s.wy, s.wz = found, 0, s.hx, s.hy, s.hz
      end
    end
  end
  local x, y, z = 0, 0, 0
  local q = s.pair >= 0 and carPos(s.pair)
  if q then x, y, z = (q.x - p.x) / 2, (q.y - p.y) / 2, (q.z - p.z) / 2 end
  if s.mix < 1 then
    local r = 1 - s.mix * s.mix * (3 - 2 * s.mix)
    x, y, z = x + (s.wx - x) * r, y + (s.wy - y) * r, z + (s.wz - z) * r
  end
  s.hx, s.hy, s.hz = x, y, z
  s.ax, s.ay, s.az = p.x + x, p.y + AIM_UP + y, p.z + z
end

-- the filmed car changed: point `to` at the new one and glide there if it is close to the picture
local function switchCar(p, canGlide)
  local old = carPos(to.car)
  to, from = from, to
  to.car, to.last, to.tx = car.index, nil, nil
  follow(to, p, 0)
  aim(to, p, 0, true)
  glide = 1
  if not canGlide or not old then return end
  local ux, uy, uz, vx, vy, vz = ax - cx, ay - cy, az - cz, p.x - cx, p.y + AIM_UP - cy, p.z - cz
  local cosine = (ux * vx + uy * vy + uz * vz) / math.max(math.sqrt((ux * ux + uy * uy + uz * uz) * (vx * vx + vy * vy + vz * vz)), 1e-6)
  local gap = math.sqrt((to.x - cx) ^ 2 + (to.y - cy) ^ 2 + (to.z - cz) ^ 2)
  if cosine < GLIDE_COS or gap > GLIDE_M then return end
  glide, glideS = 0, math.clamp(GLIDE_PER_SQRT_M * math.sqrt(gap), GLIDE_MIN_S, GLIDE_MAX_S)
  for i = 1, 6 do off0[i], rate0[i] = off[i], rate[i] end
end

local function blend(i, value, step)
  if glide * glideS > step * 1.5 and step > 0 then rate[i] = (value - off[i]) / step else rate[i] = 0 end -- the first frame has no earlier value
  off[i] = value
end

function script.update(dt)
  local p = car.position
  if n == 0 then -- no flight: a plain high chase view, so the picture is never broken
    if not told then
      told = true
      planFlight() -- once more, in case the track was not known yet when the script loaded
      if problem then ac.setMessage('Helicopter camera', 'No flight for this track: ' .. problem) end
    end
    pos:set(p):addScaled(car.look, -14)
    pos.y = p.y + 6
    dir:set(p):sub(pos):normalize()
    ac.Camera.position, ac.Camera.direction, ac.Camera.up, ac.Camera.fov = pos, dir, up, 45
    return
  end

  local onScreen = sim.frame - lastFrame <= 2 -- false when this camera was not in use just before
  lastFrame = sim.frame
  local step = dt > 0 and dt or ac.getUI().dt -- the camera keeps moving while a replay is paused
  if car.index ~= to.car then
    switchCar(p, onScreen and to.car >= 0)
  else
    local jumped = follow(to, p, step) or not onScreen
    if jumped then glide = 1 end -- a replay jump: no glide across it
    aim(to, p, step, jumped)
  end

  cx, cy, cz, ax, ay, az = to.x, to.y, to.z, to.ax, to.ay, to.az
  local q = glide < 1 and carPos(from.car)
  if q and not follow(from, q, step) then -- both shots stay live, so nothing jerks when the glide begins or ends
    aim(from, q, step, false)
    glide = math.min(glide + step / glideS, 1)
    local r = 1 - glide * glide * (3 - 2 * glide)
    local c = CARRY_S * (1 - math.exp(-glide * glideS / CARRY_S))
    blend(1, (from.x + off0[1] + rate0[1] * c - cx) * r, step)
    blend(2, (from.y + off0[2] + rate0[2] * c - cy) * r, step)
    blend(3, (from.z + off0[3] + rate0[3] * c - cz) * r, step)
    blend(4, (from.ax + off0[4] + rate0[4] * c - ax) * r, step)
    blend(5, (from.ay + off0[5] + rate0[5] * c - ay) * r, step)
    blend(6, (from.az + off0[6] + rate0[6] * c - az) * r, step)
    cx, cy, cz, ax, ay, az = cx + off[1], cy + off[2], cz + off[3], ax + off[4], ay + off[5], az + off[6]
  else
    glide = 1
    for i = 1, 6 do off[i], rate[i] = 0, 0 end
  end

  pos:set(cx, cy, cz)
  dir:set(ax - cx, ay - cy, az - cz):normalize()
  local dist = math.max(math.sqrt((ax - cx) ^ 2 + (az - cz) ^ 2), 20)
  ac.Camera.position = pos
  ac.Camera.direction = dir
  ac.Camera.up = up
  ac.Camera.fov = math.deg(2 * math.atan(math.tan(math.atan(ZOOM_A * dist ^ -ZOOM_B) * ZOOM) * ASPECT))
end
