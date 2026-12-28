# Persistence: Spring Data, schema evolution and indices

Read this when the task adds or changes an entity mapping, a repository, a `@Query`, a derived query method, or a
schema change. Read `query-and-index-review.md` too: **a task that adds or changes a query reads it**, explains the
query with the engine's own tool and decides whether an index is needed. Review is run for the bucket by
`iru-database-query-review`; this file is only the Spring-specific mechanics.

## Detect the engine and the migration tool first

- Engine: the datasource driver and the Spring Data starter (`spring-boot-starter-data-jpa`, `-data-mongodb`,
  `-data-couchbase`, `-data-neo4j`). Migration tool: `springboot-stack.yml` key `migrations:` (`flamingock |
  liquibase | liquibase-mongodb | liquibase-couchbase | liquibase-neo4j | flyway | none`) or the dependency on the
  classpath. Follow the tool already in the project; never introduce a second one.
- `spring.jpa.hibernate.ddl-auto=validate` (or `none`) in every non-test profile. `update`, `create` and `create-drop`
  never touch a shared schema. `spring.jpa.open-in-view=false`.
- Mapping annotations (`@Table(indexes = ...)`, `@Index`, `@Indexed`, `@CompoundIndex`, `@QueryIndexed`) only
  **document** an index. An index that exists only in a mapping annotation is not created in production: it needs a
  change unit in the same task. Never rely on `spring.data.mongodb.auto-index-creation=true` outside tests.

## Index change units per tool

Name every index explicitly (`idx_<table>_<columns>`), put it in a **new** change unit (never edit an applied one),
make it idempotent and give it a down step.

- **Liquibase** (`db/changelog/`): a `changeSet` with `<createIndex>`, a `<preConditions onFail="MARK_RAN"><not><indexExists
  indexName="idx_orders_customer_id"/></not></preConditions>` and a `<rollback><dropIndex .../></rollback>`. For a large
  PostgreSQL table set `runInTransaction="false"` and use `<sql>CREATE INDEX CONCURRENTLY IF NOT EXISTS ...</sql>`
  with its own `<rollback>` (YAML: `runInTransaction: false` on the changeSet, an `sql` change with
  `dbms: postgresql` and `splitStatements: false`; the `indexExists` precondition still guards it). A table is large
  per the rule in `query-and-index-review.md` section 5 (more than about 100k rows, or production size unknown).
  Mongo/Couchbase/Neo4j variants use their dedicated extension change types.
- **Flyway** (`db/migration/V<n>__add_idx_orders_customer_id.sql`): plain SQL with `IF NOT EXISTS`. A
  `CREATE INDEX CONCURRENTLY` migration needs its own file and `executeInTransaction=false` (a sibling
  `V<n>__....sql.conf`, or the script-level `-- flyway:executeInTransaction=false`, per the Flyway version in use).
  Flyway Community has no undo: document the compensating migration in a comment or the report.
- **Flamingock / Mongock** (`@Change` / `@ChangeUnit` classes): create the index in the execution method guarded by an
  existence check (with Spring Data: `mongoTemplate.indexOps(c).getIndexInfo()` name check, then
  `indexOps(c).ensureIndex(new Index()...named("idx_..."))`), the inverse in `@Rollback` (`@RollbackExecution` in
  Mongock), and `transactional = false` on `@Change` (index builds are not transactional). A new `id`/`order` per
  change. Spring Boot runs Flamingock and Liquibase at startup; for rolling deploys run them as a separate pre-deploy
  step (Flamingock stages or CLI, a `liquibase update` job) and set `spring.liquibase.enabled=false` /
  `flamingock.enabled=false` in the replicas.
- **No tool detected** (`migrations: none`): do not invent one; the review writes the `CREATE INDEX` into
  `database-report.md` as "to be applied manually".

## Queries

- Derived-query method names and `@Query` text are queries for review: capture the SQL Hibernate really emits
  (`spring.jpa.show-sql` or the statistics logger in the test profile) before explaining it.
- Paginated lists use a deterministic sort; deep `OFFSET` paging on a large table becomes keyset paging
  (`Window`/`ScrollPosition`). Avoid N+1 (fetch joins, `@EntityGraph`, projections).
- Unit tests stay unit tests: the explain and the local database run belongs to the query review, not to this
  skill's test step (integration tests remain out of scope).
