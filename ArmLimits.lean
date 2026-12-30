/-!
A filter that sits between whatever is steering a robot arm and the arm itself.

Each control tick, something asks a joint to go somewhere. The filter answers with the next
position to send. Whatever was asked, that position stays inside the joint's limits, moves no
further than the speed limit allows, and changes speed no faster than the acceleration limit.

Positions are whole numbers of microradians, and speeds are microradians per tick.
-/

namespace ArmLimits

/-- One joint's limits. -/
structure Limits where
  lo : Int
  hi : Int
  /-- The furthest the joint may move in one tick. -/
  speed : Nat
  /-- The most the speed may change in one tick. -/
  accel : Nat
  accel_pos : 0 < accel

/-- The last position sent, and how far it was from the one before. -/
structure State where
  pos : Int
  vel : Int

/-- How far a joint travels if it brakes as hard as allowed, starting at speed `v`. -/
def stopping (accel v : Nat) : Nat :=
  if accel = 0 ∨ v ≤ accel then 0 else (v - accel) + stopping accel (v - accel)
termination_by v

/-- The joint can still stop inside its limits, in whichever direction it is moving. -/
def Safe (l : Limits) (s : State) : Prop :=
  -(l.speed : Int) ≤ s.vel ∧ s.vel ≤ l.speed ∧
  l.lo ≤ s.pos - stopping l.accel (-s.vel).toNat ∧
  s.pos + stopping l.accel s.vel.toNat ≤ l.hi

instance (l : Limits) (s : State) : Decidable (Safe l s) := by unfold Safe; infer_instance

/-- The speed one tick later when braking as hard as allowed. -/
def brake (accel : Nat) (v : Int) : Int :=
  if 0 ≤ v then max 0 (v - accel) else min 0 (v + accel)

/-- Halve the range `fuel` times to find the fastest speed that can still stop within `gap`. -/
def search (accel : Nat) (gap low high : Int) : Nat → Int
  | 0 => low
  | fuel + 1 =>
    let mid := (low + high + 1) / 2
    if mid + stopping accel mid.toNat ≤ gap then search accel gap mid high fuel
    else search accel gap low (mid - 1) fuel

/-- A good speed for getting to `target`. Nothing is proved about it: `next` checks what it returns. -/
def propose (l : Limits) (s : State) (target : Int) : Int :=
  let target := max l.lo (min l.hi target)
  let toward (gap vel : Int) : Int :=
    let low := max (vel - l.accel) (-(l.speed : Int))
    let high := min (vel + l.accel) l.speed
    if high + stopping l.accel high.toNat ≤ gap then high else search l.accel gap low high 40
  if s.pos ≤ target then toward (target - s.pos) s.vel else -toward (s.pos - target) (-s.vel)

/-- The speed wanted for a request. A joint that was asked for nothing usable brakes. -/
def wanted (l : Limits) (s : State) : Option Int → Int
  | some target => propose l s target
  | none => brake l.accel s.vel

/-- The next position to send: the wanted move if it passes the check, otherwise a braking one. -/
def next (l : Limits) (s : State) (request : Option Int) : State :=
  let vel := wanted l s request
  if Safe l ⟨s.pos + vel, vel⟩ ∧ vel ≤ s.vel + l.accel ∧ s.vel - l.accel ≤ vel then ⟨s.pos + vel, vel⟩
  else ⟨s.pos + brake l.accel s.vel, brake l.accel s.vel⟩

/-! ## What is proved -/

theorem stopping_step (a v : Nat) (ha : 0 < a) : (v - a) + stopping a (v - a) = stopping a v := by
  rw [stopping.eq_1 a v]
  split
  · rename_i h
    have hv : v - a = 0 := by omega
    rw [hv, stopping.eq_1]; simp
  · rfl

theorem stopping_zero (a : Nat) : stopping a 0 = 0 := by rw [stopping.eq_1]; simp

/-- Braking keeps a joint that can stop inside its limits in a state where it still can. -/
theorem brake_safe (l : Limits) (s : State) (h : Safe l s) :
    Safe l ⟨s.pos + brake l.accel s.vel, brake l.accel s.vel⟩ := by
  obtain ⟨h1, h2, h3, h4⟩ := h
  have ha := l.accel_pos
  unfold Safe brake
  dsimp only
  split
  · rename_i hv
    have e : (max 0 (s.vel - (l.accel : Int))).toNat = s.vel.toNat - l.accel := by omega
    have e' : (-(max 0 (s.vel - (l.accel : Int)))).toNat = 0 := by omega
    have z : (-s.vel).toNat = 0 := by omega
    have st := stopping_step l.accel s.vel.toNat ha
    rw [z, stopping_zero] at h3
    rw [e, e', stopping_zero]
    refine ⟨?_, ?_, ?_, ?_⟩ <;> omega
  · rename_i hv
    have e : (-(min 0 (s.vel + (l.accel : Int)))).toNat = (-s.vel).toNat - l.accel := by omega
    have e' : (min 0 (s.vel + (l.accel : Int))).toNat = 0 := by omega
    have z : s.vel.toNat = 0 := by omega
    have st := stopping_step l.accel (-s.vel).toNat ha
    rw [z, stopping_zero] at h4
    rw [e, e', stopping_zero]
    refine ⟨?_, ?_, ?_, ?_⟩ <;> omega

/-- Whatever is asked, a joint that can stop inside its limits stays able to. -/
theorem next_safe (l : Limits) (s : State) (request : Option Int) (h : Safe l s) :
    Safe l (next l s request) := by
  unfold next
  dsimp only
  split
  · rename_i ok; exact ok.1
  · exact brake_safe l s h

/-- The new position is exactly one move away from the old one. -/
theorem next_pos (l : Limits) (s : State) (request : Option Int) :
    (next l s request).pos = s.pos + (next l s request).vel := by
  unfold next; dsimp only; split <;> rfl

/-- The speed changes by no more than the acceleration limit. -/
theorem next_accel (l : Limits) (s : State) (request : Option Int) :
    (next l s request).vel ≤ s.vel + l.accel ∧ s.vel - l.accel ≤ (next l s request).vel := by
  unfold next
  dsimp only
  split
  · rename_i ok; exact ok.2
  · unfold brake; dsimp only; split <;> omega

/-- A safe joint is inside its limits. -/
theorem safe_inside (l : Limits) (s : State) (h : Safe l s) : l.lo ≤ s.pos ∧ s.pos ≤ l.hi := by
  obtain ⟨_, _, h3, h4⟩ := h
  constructor <;> omega

/-- A joint standing still inside its limits is a safe place to start. -/
theorem start_safe (l : Limits) (p : Int) (h : l.lo ≤ p ∧ p ≤ l.hi) : Safe l ⟨p, 0⟩ := by
  unfold Safe
  dsimp only
  have e : ((0 : Int)).toNat = 0 := rfl
  have e' : (-(0 : Int)).toNat = 0 := rfl
  rw [e, e', stopping_zero]
  refine ⟨?_, ?_, ?_, ?_⟩ <;> omega

/-! ## The whole arm, for as long as it runs -/

/-- A joint that is known to be safe. The program can only hold joints of this type. -/
structure Joint where
  limits : Limits
  state : State
  safe : Safe limits state

/-- Start a joint at its measured position, or refuse if that is outside its limits. -/
def Joint.start? (l : Limits) (p : Int) : Option Joint :=
  if h : l.lo ≤ p ∧ p ≤ l.hi then some ⟨l, ⟨p, 0⟩, start_safe l p h⟩ else none

/-- One tick for one joint. -/
def Joint.tick (j : Joint) (request : Option Int) : Joint :=
  ⟨j.limits, next j.limits j.state request, next_safe _ _ _ j.safe⟩

/-- Everything a joint is sent over a run, for any list of requests of any length. -/
def Joint.run (j : Joint) : List (Option Int) → List State
  | [] => []
  | r :: rest => (j.tick r).state :: (j.tick r).run rest

/-- No list of requests, however long or hostile, gets a joint sent outside its limits
or moved faster than its speed limit. -/
theorem run_inside (j : Joint) (requests : List (Option Int)) :
    ∀ s ∈ j.run requests, j.limits.lo ≤ s.pos ∧ s.pos ≤ j.limits.hi ∧
      -(j.limits.speed : Int) ≤ s.vel ∧ s.vel ≤ j.limits.speed := by
  induction requests generalizing j with
  | nil => intro s hs; cases hs
  | cons r rest ih =>
    intro s hs
    cases hs with
    | head =>
      have h := (j.tick r).safe
      have i := safe_inside _ _ h
      exact ⟨i.1, i.2, h.1, h.2.1⟩
    | tail _ hs => exact ih (j.tick r) s hs

end ArmLimits
