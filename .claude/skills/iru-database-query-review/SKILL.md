---
name: iru-database-query-review
description: "Invoke as `/iru-database-query-review [<path-or-query>] [env: <name>,...]`. Reviews every new or changed database query in the diff (or the argument): explains it with the engine's own tool, checks indices locally and on named read-only environments, generates index change units in the project's migration tool, and writes verdicts to database-report.md. Run by the stack task-group skills in a sonnet sub-agent."
model: sonnet
effort: high
---

# Query and index review

Review the queries a change adds or modifies, decide whether each needs an index, and leave the index as a
production-safe change unit of the project's schema-evolution tool. All engine-specific detail (explain commands,
catalogue queries, design rules, safe-build rules, environment policy, report block) is in
`reference/query-and-index-review.md`: read it first and follow it. This skill never executes writes or DDL against
anything but the local throwaway database, and generated change units are never run against another environment.

Dispatch: the stack task-group skills run this skill in a general-purpose sub-agent with `model: "sonnet"` (not
`iru-gate-runner`: this skill writes change units and `database-report.md`, and that runner has no Write/Edit tools),
pass the stack in the arguments, and receive only the compact summary of Step 7, not the plans.

## Step 1 — Resolve the scope and the stack

- Scope: the argument if given (a path, a class or a query text); otherwise the uncommitted and branch-only diff
  (`git diff` against the base branch). Collect every new or changed query (workflow step 1 of the reference). If none
  are found, report "no queries in scope" and stop.
- Stack: reuse this conversation's `iru-explore` Tech stack (`Database:`, `Schema migrations:`, local database
  availability, connected database MCPs) or the stack details given in the arguments (`stack: ...`). When run from a
  task-group gate (a sub-agent, no conversation), never invoke `iru-explore` and never ask the user: detect the engine
  and migration tool directly from the files with `iru-explore`'s rules. Run `Skill({skill: "iru-explore"})` only in a
  standalone, interactive run where neither source exists.
- `env: <name>,...` lists the further environments the user wants checked. Nothing named means local only, and every
  report block says `no further environments requested`.

## Step 2 — Start the local database

Use the project's own mechanism (existing Compose service, Testcontainers, Dev Services, test profile), apply every
migration including any new change unit (except one from the diff that creates an index Step 4 would judge redundant:
check it against the existing indices first and do not apply it), and load representative volume where the plan depends on it. If no local
database can be started, mark every query `not verifiable` with the reason, continue with Steps 5-7 and do not fail.

## Step 3 — Explain each query

Capture the statement the ORM really emits, explain it with the engine's tool, read the plan, and match a root cause
(reference sections 1, 2, 4). `EXPLAIN ANALYZE` only for read queries and only locally; write queries get plan-only
explain or a rolled-back transaction.

## Step 4 — Check indices and decide

Check existing indices locally (reference section 3) and, for each named environment, through a connected read-only
database MCP or a connection the user provides (never credentials typed by you, never DDL, never a write): list the
indices present and missing. Report redundant-prefix and unused indices; a change unit in the diff that creates a
redundant-prefix or duplicate index is reported with "remove this change unit" and counts as a gate failure (never
delete it yourself). Decide the verdict per query.

## Step 5 — Generate index change units

For each needed index, write the index as a change unit in the detected migration tool (Liquibase, Flyway,
Mongock/Flamingock, Alembic, Django, EF Core, Prisma, TypeORM, Laravel, Doctrine) following reference section 5:
production-safe, idempotent, reversible, never editing an applied unit, expand/contract for destructive changes; for
the exact syntax read the stack's persistence reference when installed (reference section 5). The verdict becomes
`needs a new index → added`. A `not verifiable` query gets no change unit, only an unverified candidate. Apply it
to the local database and re-explain to show the plan after. When no migration tool is detected, write the
`CREATE INDEX` into the report as "to be applied manually" (verdict `needs a new index → to be applied manually`),
add it to the project's schema file when one exists, and do not execute it. Keep the write rule of
`iru-database-code-one-task`: queries and DDL for shared environments are generated only.

## Step 6 — Write `database-report.md`

Append one block per query in the format of reference section 6 to `database-report.md` at the repository root (create
it if missing, never overwrite earlier entries). State plainly that the user should verify it before relying on it; this
skill never runs `git add` or `git commit`.

## Step 7 — Report

Return a compact summary: queries reviewed, verdict counts, change units created (paths), environments checked and
what was missing, anything `not verifiable` with the reason, and the pass/fail outcome for gates as reference section 6 defines it: a needed index without a change unit, an index
without a change unit, or a redundant index change unit is a failure; `needs a new index → to be applied manually` and
`not verifiable` are warnings.
