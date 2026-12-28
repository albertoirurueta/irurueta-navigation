# Query and index review

Shared guidance for reviewing every new or changed database query and deciding whether it needs an index. This file is
shared byte-identical by every skill that reads it (canonical copy: `iru-database-query-review/reference/`); change one,
copy it to all. It describes engines and migration tools generically; detect the real ones at runtime (`iru-explore`
`Database:` and `Schema migrations:` lines) and never hardcode names from this file into a project.

## 1. Workflow

1. **Identify the queries.** From the diff (or the argument), list every new or changed query: raw SQL, repository
   methods and derived queries, JPQL/HQL, QueryDSL/criteria, ORM calls, aggregation pipelines, N1QL, Cypher, search DSL.
2. **Capture the statement the ORM really emits.** Never explain the ORM expression, explain the SQL it produces:
   Hibernate `show_sql`/statistics logging, SQLAlchemy `echo=True`, Django `str(qs.query)` or `QuerySet.explain()`,
   EF Core `ToQueryString()`, Prisma `log: ['query']`, TypeORM `logging: true`, Laravel `toSql()` / query log, Doctrine
   `getSQL()`. Record the real bind-parameter shapes (a plan for a literal can differ from the plan for a parameter).
3. **Explain** the statement with the engine's own tool (section 2) against a database that holds representative data
   volume and the current schema (all migrations applied).
4. **Read the plan:** scan versus seek, join strategy (nested loop, hash, merge), sort and whether it spills, rows
   examined versus rows returned, estimated versus actual rows, buffers/IO.
5. **Match a root cause** from the anti-patterns and design rules (section 4): missing index, non-sargable predicate,
   wrong column order, stale statistics, deep offset, N+1, over-fetching.
6. **Decide.** Verdict per query: `appropriate index`, `needs a new index → added` (change unit created),
   `needs a new index → to be applied manually` (no migration tool), `full scan accepted` (tiny or bounded table, with
   the reason) or `not verifiable`. When the verdict is `not verifiable`, generate no change unit: record the candidate
   index under "Index decision" as unverified and leave the decision to the user.
7. **If an index is needed**, add it as a change unit of the project's migration tool (section 5), apply it locally,
   and **re-explain**; the report shows plan before and after.

## 2. Explain commands per engine

| Engine | Plan only | Plan with execution |
|---|---|---|
| PostgreSQL | `EXPLAIN` | `EXPLAIN (ANALYZE, BUFFERS)` |
| MySQL / MariaDB | `EXPLAIN` / `EXPLAIN FORMAT=TREE` | `EXPLAIN ANALYZE` (MySQL 8.0.18+, MariaDB `ANALYZE`) |
| SQL Server | `SET SHOWPLAN_XML ON` | `SET STATISTICS PROFILE ON` / `SET STATISTICS IO, TIME ON` |
| Oracle | `EXPLAIN PLAN FOR ...` then `SELECT * FROM TABLE(DBMS_XPLAN.DISPLAY)` | `DBMS_XPLAN.DISPLAY_CURSOR` with `GATHER_PLAN_STATISTICS` |
| DB2 | `EXPLAIN PLAN FOR` + `db2exfmt` | n/a |
| MongoDB | `explain("queryPlanner")` | `explain("executionStats")` (also `allPlansExecution`) |
| Couchbase | `EXPLAIN <n1ql>` | `PROFILE` setting on the request (`profile=timings`) |
| Elasticsearch | `_validate/query?explain` | `"profile": true` in the search body |
| Neo4j | `EXPLAIN` | `PROFILE` |

**`EXPLAIN ANALYZE` (and every "with execution" form) runs the statement.** Therefore: read queries only; never for
`INSERT`/`UPDATE`/`DELETE`/`MERGE`/DDL (for writes use plan-only `EXPLAIN`, or wrap in a rolled-back transaction on a
local database); and only against the local database unless the user explicitly allows another environment.

What to read: PostgreSQL `Seq Scan` vs `Index Scan`/`Index Only Scan`/`Bitmap Heap Scan`, `Rows Removed by Filter`,
`Sort Method: external merge`, `Buffers: shared read`; MySQL `type: ALL` vs `ref`/`range`, `rows`, `Using filesort`;
SQL Server `Table Scan`/`Clustered Index Scan` vs `Index Seek`, key lookups; MongoDB `COLLSCAN` vs `IXSCAN`,
`totalDocsExamined` vs `nReturned`, in-memory `SORT` stage; Neo4j `AllNodesScan`/`NodeByLabelScan` vs `NodeIndexSeek`.

## 3. Index existence, unused and duplicate indices

Check whether an index already exists before creating one (and in other environments, whether it is present there):

| Engine | Existing indices |
|---|---|
| PostgreSQL | `SELECT indexname, indexdef FROM pg_indexes WHERE tablename = '<t>'` |
| MySQL / MariaDB | `SELECT index_name, seq_in_index, column_name FROM information_schema.statistics WHERE table_name = '<t>' ORDER BY index_name, seq_in_index` |
| SQL Server | `SELECT i.name, c.name FROM sys.indexes i JOIN sys.index_columns ic ON ... JOIN sys.columns c ON ... WHERE i.object_id = OBJECT_ID('<t>')` |
| Oracle | `SELECT index_name, column_name FROM all_ind_columns WHERE table_name = '<T>'` |
| MongoDB | `db.<c>.getIndexes()` |
| Couchbase | `SELECT * FROM system:indexes WHERE keyspace_id = '<bucket>'` |
| Neo4j | `SHOW INDEXES` |

Unused and duplicate checks:

- PostgreSQL unused: `SELECT relname, indexrelname, idx_scan FROM pg_stat_user_indexes WHERE idx_scan = 0` (only
  meaningful on a database with real traffic and after a long enough statistics window; never drop on local data).
- MySQL: `sys.schema_unused_indexes`; SQL Server: `sys.dm_db_index_usage_stats`; MongoDB: `$indexStats`.
- **Redundant prefix:** an index whose columns are a leading prefix of another index on the same table (`(a)` next to
  `(a, b)`) is redundant for reads (unique and constraint-backing indices excepted); report it and propose dropping it
  in a later contract change, never in the same release.

## 4. Index design rules and anti-patterns

Design rules:

- **Selectivity.** Index columns that filter many rows out. A low-cardinality column alone (boolean, status with few
  values) rarely pays; combine it as a trailing or partial-index predicate.
- **Leftmost prefix.** A composite index `(a, b, c)` serves `a`, `a,b`, `a,b,c` predicates, not `b` alone. Put equality
  columns first, then range, then sort columns matching the `ORDER BY` direction.
- **MongoDB ESR.** Order compound index keys: Equality, then Sort, then Range. A range before the sort key forces an
  in-memory sort.
- **Covering indices.** Add the selected columns so the engine answers from the index alone: PostgreSQL/SQL Server
  `INCLUDE (...)`, MySQL trailing columns. Only for hot queries; wide indices cost writes and space.
- **Partial and expression indices.** `CREATE INDEX ... WHERE <predicate>` (PostgreSQL, SQL Server filtered index,
  MongoDB `partialFilterExpression`) for queries that always carry that predicate; expression indices
  (`lower(email)`) for queries filtering on the same expression.
- **Unique constraints** are indices: do not add a second plain index on a unique column.
- **When not to index:** tiny tables, write-heavy tables where the read is rare, columns never filtered or joined on,
  queries that return a large fraction of the table, duplicates of an existing prefix. A justified `full scan accepted`
  is a valid verdict.
- **Foreign keys** used in joins or cascading deletes usually need an index on the referencing column (PostgreSQL does
  not create it automatically).

Anti-patterns to report:

- **Non-sargable predicates:** a function or cast on the indexed column (`WHERE lower(email) = ?`, `WHERE date(created) =
  ?`, `WHERE col + 1 = ?`), a leading wildcard `LIKE '%x'`, implicit type conversion, `OR` across different columns,
  `NOT IN`/`<>` expecting a seek. Fix by rewriting the predicate or adding an expression index.
- **Deep `OFFSET`:** `OFFSET n` reads and discards n rows; use keyset (seek) pagination on an indexed, unique, ordered key.
- **N+1:** one query per parent row from lazy loading; fix with a fetch join, batch/IN loading or a projection, and
  confirm by counting statements in a test.
- **`SELECT *` / over-fetching:** blocks covering indices and moves needless data; select the needed columns or a projection.
- **Unbounded results:** no `LIMIT`/page size on a user-driven query.
- **Wrong sort key order** relative to the index (MongoDB ESR violation, mixed `ASC`/`DESC` without a matching index).

## 5. Safe change units for indices

The index is a **change unit of the project's schema-evolution tool**, never an ORM auto-DDL side effect
(`ddl-auto=update`, `synchronize: true`, `create_all()` and similar stay off in anything but throwaway tests; use
`validate`/`none`). Mapping annotations (`@Table(indexes)`, `@Indexed`, `Meta.indexes`, `@@index`) document the index and
are only valid **together with** the change unit.

Treat a table as **large** when the user or the plan says so, when the local database or a named environment reports
more than about 100k rows (`SELECT reltuples FROM pg_class WHERE relname = '<t>'`,
`information_schema.tables.table_rows`, `db.<c>.estimatedDocumentCount()`), or when its production size is unknown.
When in doubt, use the non-blocking build.

Per engine, building on a table that may be large:

- **PostgreSQL:** `CREATE INDEX CONCURRENTLY` (and `DROP INDEX CONCURRENTLY`) cannot run inside a transaction block: mark
  the change unit non-transactional (Flyway `executeInTransaction=false`, Liquibase `runInTransaction="false"`, Alembic
  `autocommit_block()`, Django `atomic = False` with `AddIndexConcurrently`). A failed concurrent build leaves an
  `INVALID` index: check `pg_index.indisvalid` and drop it before retrying.
- **MySQL / MariaDB:** online DDL (`ALGORITHM=INPLACE, LOCK=NONE`); state the algorithm explicitly so it fails instead of
  silently locking.
- **SQL Server:** `WITH (ONLINE = ON)` where the edition supports it; otherwise schedule a window.
- **Oracle:** `CREATE INDEX ... ONLINE`.
- **MongoDB:** indices build in the background in current versions; on replica sets prefer a rolling build, and use
  partial/sparse indices where applicable.
- **Elasticsearch/Neo4j/Couchbase:** use the tool's non-blocking creation (Couchbase `WITH {"defer_build": true}` then
  `BUILD INDEX`; Neo4j `CREATE INDEX ... IF NOT EXISTS`).

Rules for every tool:

- **Idempotent:** guard with existence checks so a re-run succeeds: Liquibase `<preConditions onFail="MARK_RAN">` with
  `indexExists`, SQL `CREATE INDEX IF NOT EXISTS` / `DROP INDEX IF EXISTS`, Alembic/Django/EF Core migrations are
  naturally ordered but still use `IF NOT EXISTS` for raw SQL, Flamingock check before `createIndex`.
- **Reversible:** supply the down step (Liquibase `<rollback>`, Flyway undo or a documented compensating migration,
  Alembic `downgrade`, Django reverse operation, EF Core `Down`, Flamingock `@Rollback`, Mongock `@RollbackExecution`).
  Prisma Migrate has no down migrations: record the compensating `DROP INDEX` as a comment in the migration file and in
  the report.
- **No migration tool:** write the `CREATE INDEX` into the report as "to be applied manually", never execute it, and add
  the same statement to the project's schema file (such as `schema.sql`) when one exists.
- **Stack syntax:** for the exact form in a given framework, read that stack's persistence reference when it is
  installed (`iru-<key>-code-one-task/reference/persistence.md`, `models-and-orm.md`, `jpa-and-persistence.md`,
  `persistence-panache.md`, `laravel.md`).
- **Never edit an applied change unit** (checksum validation fails or the change silently never runs elsewhere); add a new one.
- **Expand/contract** for destructive or breaking changes (drop index, drop/rename column, change type): expand (add the
  new structure, deploy code that works with both), migrate data, contract (drop the old) in a later release. Index
  creation is an expand change (apply before deploying the code); drops are contract changes (apply after).
- **Name indices explicitly** (`idx_<table>_<columns>`) so the change unit, the mapping and the report agree.
- **Migrations run as a separate step** before the rollout, not at application startup of every replica.
- Generated only: change units are written to the repository like any source file; they are never executed against a
  non-local environment by this workflow.

## 6. Environment policy and report format

**Environment policy**

1. **Local first.** Use the project's own local database: an existing Compose service, Testcontainers, Quarkus Dev
   Services or the test profile. Start it, apply all migrations (including the new change unit), load or generate
   representative volume (planner choices on 10 rows say nothing), then explain. If no local database can be started
   (no Docker, no image, no licence), the verdict is `not verifiable` with the reason; the run continues and it is a
   warning, not a failure.
2. **Other environments only when the user names them** (for example "staging"). Use a connected read-only database MCP
   or a connection the user provides. Allowed there: catalogue queries (section 3), plan-only `EXPLAIN`, `EXPLAIN
   ANALYZE` of a read query only if the user explicitly allows it. Never DDL, never `EXPLAIN ANALYZE` of a write, never
   a write of any kind.
3. **Never ask for, type or store credentials.** If access needs a secret, ask the user to connect an MCP or run the
   command themselves and paste the output.
4. Nothing named means local only; do not probe other environments to look for one.

**Per-query report block** (appended to `database-report.md`, one per query):

````markdown
### Query: <short name> (<task / file:line>)

- Text:
  ```sql
  <the statement as the database receives it>
  ```
- Engine / table size: <engine and version>, <approximate rows>
- Plan before: <key lines: scan type, rows examined vs returned, time>
- Index decision: <index definition, or why none>
- Plan after: <key lines, or `n/a`>
- Verdict: `appropriate index` | `needs a new index → added` | `needs a new index → to be applied manually` |
  `full scan accepted` | `not verifiable` (<reason>)
- Change unit: <file path and tool, or `none`, or `to be applied manually: CREATE INDEX ...` when no migration tool exists>
- Environments checked: local (<how it was started>); <named environment: index → present | missing, one line per
  required index> — or `no further environments requested` when none was named
- Deploy note: apply before the rollout (expand) | after the rollout (contract) | n/a
````

Verdict meaning for gates: a needed index without a change unit, an index declared without a change unit, or a change
unit in the diff that creates a redundant-prefix or duplicate index (reported as "remove this change unit") fails the
review; `needs a new index → to be applied manually` (no migration tool exists) and `not verifiable` are warnings.
