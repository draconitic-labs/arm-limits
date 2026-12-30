import ArmLimits
open ArmLimits

/-- Whole numbers only. Anything else, such as `nan`, an empty field or a word, is no request. -/
def request (field : String) : Option Int := field.trimAscii.toString.toInt?

/-- `NAME lo hi speed accel start`, one joint per line of the limits file. -/
def readJoint (line : String) : Except String Joint := do
  let [name, lo, hi, speed, accel, start] := (line.splitOn " ").filter (· ≠ "")
    | throw s!"expected NAME LO HI SPEED ACCEL START, got: {line}"
  let some [lo, hi, start] := [lo, hi, start].mapM String.toInt? | throw s!"{name}: not whole numbers"
  let some [speed, accel] := [speed, accel].mapM String.toNat? | throw s!"{name}: not whole numbers"
  if h : 0 < accel then
    match Joint.start? ⟨lo, hi, speed, accel, h⟩ start with
    | some j => return j
    | none => throw s!"{name}: starts at {start}, outside {lo} to {hi}"
  else throw s!"{name}: the acceleration limit has to be above zero"

def send (output : IO.FS.Stream) (joints : List Joint) : IO Unit := do
  output.putStrLn (",".intercalate (joints.map fun j => toString j.state.pos))
  output.flush

/-- After the input ends: the braking positions, until every joint is standing still. -/
partial def stop (output : IO.FS.Stream) (joints : List Joint) : IO Unit := do
  if joints.all (·.state.vel == 0) then return
  let joints := joints.map (·.tick none)
  send output joints
  stop output joints

/-- One line of requests in, one line of positions out. -/
partial def loop (input output : IO.FS.Stream) (joints : List Joint) : IO Unit := do
  let line ← input.getLine
  if line.isEmpty then return ← stop output joints
  let fields := line.splitOn ","
  let joints := joints.mapIdx fun i j => j.tick (fields[i]?.bind request)
  send output joints
  loop input output joints

def main (args : List String) : IO UInt32 := do
  let [file] := args | IO.eprintln "usage: arm-limits LIMITS_FILE"; return 2
  let lines := (← IO.FS.lines file).toList.filter fun l => !l.trimAscii.isEmpty && !l.startsWith "#"
  match lines.mapM readJoint with
  | .error e => IO.eprintln e; return 1
  | .ok joints => loop (← IO.getStdin) (← IO.getStdout) joints; return 0
