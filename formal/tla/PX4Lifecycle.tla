-------------------------- MODULE PX4Lifecycle --------------------------
EXTENDS Integers

CONSTANTS Fault, JoinCanFail
ASSUME Fault \in {"none", "deleteOnTimeout", "skipTail", "reuseWaiter", "skipReader", "lostWake", "skipFinalClear"}
ASSUME JoinCanFail \in BOOLEAN

\* Two successive owners at the same address. Two independent stop callers.
Generations == 1..2
Callers == 1..2
Free == 0
Failed == -1

VARIABLES generation, live, stopping, waiter, reader, worker, pending,
          subscribed, notifying, armed, dispatch

state == <<generation, live, stopping, waiter, reader, worker, pending,
           subscribed, notifying, armed, dispatch>>
admin == <<generation, live, stopping, waiter, reader>>
sources == <<subscribed, notifying, armed, dispatch>>

Init ==
    /\ generation = 0 /\ live = FALSE /\ stopping = FALSE /\ reader = FALSE
    /\ waiter = [i \in Callers |-> Free]
    /\ worker = "idle" /\ pending = FALSE
    /\ subscribed = FALSE /\ notifying = FALSE /\ armed = FALSE /\ dispatch = "idle"

\* Successful installation under px4_modules_mutex, including initial wake.
Start ==
    /\ ~live /\ generation < 2
    /\ generation' = generation + 1 /\ live' = TRUE /\ subscribed' = TRUE /\ pending' = TRUE
    /\ UNCHANGED <<stopping, waiter, reader, worker, notifying, armed, dispatch>>

\* A reader holds the module lock through formatting, beyond snapshot copy.
Read ==
    /\ live /\ ~reader /\ reader' = TRUE
    /\ UNCHANGED <<generation, live, stopping, waiter, worker, pending, sources>>

ReleaseReader ==
    /\ reader /\ reader' = FALSE
    /\ UNCHANGED <<generation, live, stopping, waiter, worker, pending, sources>>

Request(i) ==
    /\ live /\ ~reader /\ waiter[i] \notin Generations
    /\ waiter' = [waiter EXCEPT ![i] = generation]
    /\ stopping' = TRUE
    /\ pending' = (pending \/ Fault # "lostWake")
    /\ UNCHANGED <<generation, live, reader, worker, sources>>

\* No module lock is held between polls. No progress of simulation time is required.
Poll(i) ==
    /\ ~reader /\ waiter[i] \in Generations
    /\ ~live \/ waiter[i] # generation
    /\ waiter' = [waiter EXCEPT ![i] = IF live /\ Fault = "reuseWaiter"
                                       THEN generation ELSE Free]
    /\ UNCHANGED <<generation, live, stopping, reader, worker, pending, sources>>

Abort(i) ==
    /\ waiter[i] \in Generations \/ (reader /\ waiter[i] = Free)
    /\ waiter' = [waiter EXCEPT ![i] = Failed]
    /\ live' = IF Fault = "deleteOnTimeout" /\ worker = "run" /\ waiter[i] = generation
               THEN FALSE ELSE live
    /\ UNCHANGED <<generation, stopping, reader, worker, pending, sources>>

\* DeviceNode publication and unregistration serialize on the callback list.
EnterInput ==
    /\ subscribed /\ ~notifying /\ notifying' = TRUE
    /\ UNCHANGED <<admin, worker, pending, subscribed, armed, dispatch>>

Notify ==
    /\ notifying /\ notifying' = FALSE /\ pending' = TRUE
    /\ UNCHANGED <<admin, worker, subscribed, armed, dispatch>>

\* An armed next deadline can coexist with the tail of the current dispatch.
Fire ==
    /\ armed /\ dispatch = "idle"
    /\ armed' = FALSE /\ dispatch' = "call"
    /\ UNCHANGED <<admin, worker, pending, subscribed, notifying>>

Callout ==
    /\ dispatch = "call" /\ dispatch' = "tail" /\ pending' = TRUE
    /\ UNCHANGED <<admin, worker, subscribed, notifying, armed>>

ReturnDispatch ==
    /\ dispatch = "tail" /\ dispatch' = "idle"
    /\ UNCHANGED <<admin, worker, pending, subscribed, notifying, armed>>

\* A single queue worker samples should_exit once, then can be held in Run.
Dequeue ==
    /\ worker = "idle" /\ pending /\ pending' = FALSE
    /\ worker' = IF stopping THEN "detach" ELSE "run"
    /\ armed' = (armed \/ ~stopping)
    /\ UNCHANGED <<admin, subscribed, notifying, dispatch>>

FinishRun ==
    /\ worker = "run" /\ worker' = "idle"
    /\ UNCHANGED <<admin, pending, sources>>

Unregister ==
    /\ worker = "detach" /\ ~notifying
    /\ subscribed' = FALSE /\ worker' = "join"
    /\ UNCHANGED <<admin, pending, notifying, armed, dispatch>>

Join ==
    /\ worker = "join"
    /\ dispatch = "idle" \/ (Fault = "skipTail" /\ dispatch = "tail")
    /\ armed' = FALSE /\ worker' = "clear"
    /\ UNCHANGED <<admin, pending, subscribed, notifying, dispatch>>

JoinFailure ==
    /\ JoinCanFail /\ worker = "join"
    /\ worker' = "idle"
    /\ UNCHANGED <<admin, pending, sources>>

Clear ==
    /\ worker = "clear" /\ worker' = "destroy" /\ pending' = FALSE
    /\ UNCHANGED <<admin, sources>>

\* A second stop may enqueue between ScheduleClearAndWait and exit_and_cleanup.
\* WorkItem::Deinit removes that last item inside the module lifetime lock.
Destroy ==
    /\ worker = "destroy" /\ (~reader \/ Fault = "skipReader")
    /\ live' = FALSE /\ stopping' = FALSE /\ worker' = "idle"
    /\ pending' = (pending /\ Fault = "skipFinalClear")
    /\ UNCHANGED <<generation, waiter, reader, sources>>

Next ==
    \/ Start \/ Read \/ ReleaseReader
    \/ \E i \in Callers : Request(i) \/ Poll(i) \/ Abort(i)
    \/ EnterInput \/ Notify \/ Fire \/ Callout \/ ReturnDispatch
    \/ Dequeue \/ FinishRun \/ Unregister \/ Join \/ JoinFailure \/ Clear \/ Destroy
    \/ (~live /\ generation = 2 /\ UNCHANGED state)

Spec == Init /\ [][Next]_state

TypeOK ==
    /\ generation \in 0..2 /\ waiter \in [Callers -> -1..2]
    /\ worker \in {"idle", "run", "detach", "join", "clear", "destroy"}
    /\ dispatch \in {"idle", "call", "tail"}
    /\ {live, stopping, reader, pending, subscribed, notifying, armed} \subseteq BOOLEAN

NoDangling ==
    ~live => (~reader /\ worker = "idle" /\ ~pending /\ ~subscribed /\
              ~notifying /\ ~armed /\ dispatch = "idle")

NoReplacement == [][live => generation' = generation]_state
OrderlyExit == [][(live /\ ~live') => (stopping /\ worker = "destroy")]_state
WaiterBound == [][\A i \in Callers : waiter[i] \in Generations =>
                   waiter'[i] \in {waiter[i], Free, Failed}]_state
FailureRetains == [][(\E i \in Callers : waiter[i] # Failed /\ waiter'[i] = Failed)
                      => UNCHANGED <<generation, live, stopping, reader, worker, pending, sources>>]_state

\* Safety has no fairness premise. The progress configuration assumes Join succeeds.
FairSpec ==
    /\ Spec
    /\ WF_state(Dequeue) /\ WF_state(FinishRun)
    /\ WF_state(Notify) /\ WF_state(Callout) /\ WF_state(ReturnDispatch)
    /\ WF_state(ReleaseReader) /\ WF_state(Clear)
    /\ SF_state(Unregister) /\ SF_state(Join) /\ SF_state(Destroy)

Cleanup == \A g \in Generations : (live /\ generation = g /\ stopping)
                                   ~> (~live \/ generation # g)
=============================================================================
