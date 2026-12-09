---
name: invariants
description: Find the project's invariants - rules that held through every change - in its development journal (git history of both repositories, the ops journal, the constitution, the tests) by the methods of program-invariant research (Daikon, Synoptic, SZZ, metamorphic relations), and propose a check for each one nothing checks yet. Use when asked to find invariants, «правила игры», fixed points, laws of the project, «как Нётер», to research the journal, or to run the invariant researcher.
---

# Invariants of the project

An invariant is a statement that stayed true while the code around it changed. The strongest evidence: it was broken,
someone noticed, and it was restored. Each confirmed one becomes an article of `docs/constitution.md` with a CI check.
The method below is distilled from the papers in «Sources»; the numbers are from this project's journal.

## The methods in plain words

- **Templates, then falsify (Daikon).** List simple shapes of a rule (always equal, never changes, A undoes B, in a range),
  try every one on every observation, and keep the ones never broken. A rule is reported only when it could hardly hold
  by chance: Daikon's limit is a 1 % chance, e.g. «x ≠ 0» seen s times over r values: `(1 − 1/r)^s < 0.01`. It breaks
  on narrow observations: the rules then describe the tests, not the program. More runs make the set stabilize.
- **Order rules from logs (Synoptic).** Split the log into traces (here: one window session, `session_start` …
  `session_end`) and check three kinds over every pair of event types: *a always followed by b* (AFby), *a never
  followed by b* (NFby), *a always precedes b* (AP). Cheap (pairs × traces), exact for the log; the trap is NFby: most
  of them are the fixed order of scripted runs (self-test, agent eval), not a law.
- **Broken and repaired (SZZ, Śliwerski–Zimmermann–Zeller).** Find fixing commits (message says it fixes, restores,
  locks), take the lines they change, and blame them to the commit that introduced the error. A rule that was
  broken and restored several times is real. *(Read: abstract and listings only; the steps are from secondary sources.)*
- **Relations between runs (metamorphic testing, Chen et al.).** When the right answer is unknown, a relation between
  answers still is: save → open gives the same scene, edit → undo gives the scene back, the window and `kinetica-core`
  answer alike, every language binding answers byte for byte as C. Here they are already locks: `op_algebra.py`,
  `test_hosts_agree`, `test_bindings`. *(Read: abstract only.)*
- **Beliefs from code (Engler et al., Stanford, SOSP 2001).** A rule followed N times and broken k times: if k is
  small against N, the k places are likely bugs; ranked by a z statistic. *(From memory, the paper not read: check it
  before citing.)*

## Procedure

1. Base: list what is already checked (constitution articles, contracts, `gaps` in `tests/main.cpp`, laws of
   `tools/op_algebra.py`, ablation greps in CI) - one line each with its check.
2. Mine: `python3 .claude/skills/invariants/mine_journal.py` (Synoptic kinds, about 6 s on 105 000 rows);
   `--show a,b` prints the violating sessions. Group rules by cause (29 of 31 AP rules are one fact: the journal's
   snapshot comes before the first edit).
3. Explain every violation in its session before keeping or dropping the rule: an unfinished session (no
   `session_end`: a killed window), a condition the rule missed (edits in play are not snapshotted - the rule becomes
   conditional), or a real bug.
4. History: `git log` of both repositories for fixes, «замок», «вместо», reverts; SZZ the repeated ones.
5. Symmetries (Noether): what must not change when the engine, the host (window or core), the language, the machine
   and compiler, the order of `unordered_*`, the units or the interface language change.
6. Report: № | rule in one phrase | symmetry | evidence (hashes, journal counts, file:line) | checked now by |
   proposed check | method. «Проверено» (by what number) apart from «предполагаю». No invented hashes or numbers.

## Measured on this journal (2026-12-10, forecast written first)

105 092 rows, 938 sessions. Every row has `ok` (Daikon, unary): forecast held. AP: 31 rules, forecast ≥ 5 held.
«sim_stop always after sim_play»: forecast **failed** - 61 sessions stop without play (stop is idempotent; not a law).
Violations in 1-3 sessions: 3 AFby + 2 AP, forecast held: the AFby `sim_stop → journal_snapshot` one is a session
without `session_end` (2026-11-24), the two AP ones are edits made in play. NFby: 295 rules, mostly coincidence.

## Not checked

The SZZ steps and Engler's statistic from their full texts (the MSR 2005 server timed out); metamorphic relations'
ranking of strong relations (full text behind dl.acm.org); whether the 11-23 session's early edit predates the
session-start snapshot.

## Sources

- Ernst, Cockrell, Griswold, Notkin. Dynamically discovering likely program invariants to support program evolution.
  IEEE TSE 27(2), 2001 - read (justification, templates, test suite size).
- Ernst et al. The Daikon system for dynamic detection of likely invariants. Sci. Comput. Program. 69, 2007 - abstract.
- Beschastnikh, Brun, Schneider, Sloan, Ernst. Leveraging existing instrumentation to automatically infer
  invariant-constrained models (Synoptic). ESEC/FSE 2011 - read (section 2: the three kinds).
- Śliwerski, Zimmermann, Zeller. When do changes induce fixes? MSR 2005 - listings only.
- Zimmermann, Weißgerber, Diehl, Zeller. Mining version histories to guide software changes. IEEE TSE 31(6), 2005 -
  slides (support and confidence of co-change rules).
- Chen, Kuo, Liu, Poon, Towey, Tse, Zhou. Metamorphic testing: a review of challenges and opportunities. ACM CSUR 51(1),
  2018 - abstract.
- Ammons, Bodík, Larus. Mining specifications. POPL 2002 - abstract.
- Engler, Chen, Hallem, Chou, Chelf. Bugs as deviant behavior. SOSP 2001 - not read.
