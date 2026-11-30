// Given the coroutine object passed into a command

coroutine.isCancelled()   // Use as a primary test while looping in a routing

Reminder that each command *must* be named, but the names do not need to be unique
* an ID is generated for each command, which is used to differentiate


coroutine.fork(aCommand)  // to fork off the command in parallel and then continue on in the current code

----

Additional types to investigate:
* StateMachine
* Mechanism  // already seen this
* OpMode  // already seen this
  - Consider this as the overall program to be run in a given state
* Coroutine

Periodic functions now need to be run from the Robot's .periodic() (or that of the current OpMode)
- Perhaps consider adding a function to the Robot class, allowing registration?

Can now log commands that are running in AdvantageScope
- will also show what commands are *actively* running, etc.
- Can schedule update frequencies and staggering with op modes (via periodic() / addPeriodic?)

YouTube videos
- Worlds 2026 commands v3 conference (yjE1aESMols)
- Commands v3 mentor conference (a2VEwqxuYTM)
