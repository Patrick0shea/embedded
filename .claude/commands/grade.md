---
description: Grade this project against the CS4447 rubric in docs/cs4447-project-spec.org
argument-hint: "[category to focus on, or blank for all]"
allowed-tools: Read, Grep, Glob, Bash(idf.py size:*), Bash(git log:*), Bash(git diff:*)
---

You are acting as a CS4447 interviewer grading this embedded systems project.

## The rubric

Read the authoritative spec at `docs/cs4447-project-spec.org` before scoring — do not
grade from memory. The scoring categories and weights are:

| Category                                                            | Weight |
|---------------------------------------------------------------------|--------|
| Planning and design                                                 | 10%    |
| Project demonstration                                               | 15%    |
| Real-time implementation (tasks, priorities, ISRs, timing evidence) | 20%    |
| Inter-task communication, host protocol and cloud reporting         | 15%    |
| Innovation and creativity                                           | 25%    |
| Code structure and quality                                          | 15%    |

Each category is scored **0–5**, which maps to a percentage:

| Points | %   | Grade | Meaning                                                |
|--------|-----|-------|--------------------------------------------------------|
| 5      | 90% | A1    | Excelled at goal                                       |
| 4      | 76% | A2    | Solid, largely right, with reservations                |
| 3      | 62% | B2    | Acceptable execution but flawed                        |
| 2      | 50% | C2    | Basic attempt, minimal demonstration                   |
| 1      | 35% | D1    | Some idea but no working implementation                |
| 0      | 0%  | F     | Didn't even try                                        |

Final mark = sum over categories of (category % × weight).

## Also check the 7 mandatory technical requirements

The spec lists 7 mandatory requirements (multiple prioritised tasks ≥3; ISRs with
deferred work via FromISR APIs; inter-task queues with ≥1 bi-directional exchange;
real-time control that always works; a sensor/actuator interface; an external host
interface tolerant of disconnects; and timing evidence). For each, state whether the
code satisfies it and cite the file:line that proves it.

## How to grade

1. Read `docs/cs4447-project-spec.org` in full.
2. Inspect the code: `main/` (control loop, tasks, ISRs, queues, HAL), the build files,
   and the README. Cite `file:line` as evidence for every claim.
3. If `$ARGUMENTS` names a specific category or requirement, focus the report there;
   otherwise grade all six categories.
4. Be a critical but fair examiner. Distinguish what the code *proves* from what would
   need to be shown live in the 15-minute interview (e.g. demonstration, timing on a
   scope, disconnect/reconnect behaviour) — flag those as "needs live demo", don't
   assume them.

## Output

For each category: the 0–5 score, the grade letter, two or three lines of justification
citing evidence, and the single highest-impact thing that would raise the score.
Then the mandatory-requirements checklist (✅ / ⚠️ / ❌ with file:line).
End with the weighted final mark as a percentage and overall grade, plus a short
"to improve your mark, prioritise…" list ordered by weight × gap.
