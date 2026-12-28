# Persistence: EF Core, migrations and indices

Read this when the task adds or changes an EF Core entity mapping, a LINQ query, raw SQL or a schema change, in any
project shape. Read `query-and-index-review.md` as well: **a task that adds or changes a query reads it**, explains the
query with the engine's own tool and decides whether an index is needed (the bucket review is run by
`iru-database-query-review`; this file is the EF Core mechanics only).

## Detect the provider and the migration setup

- Provider from the package (`Npgsql.EntityFrameworkCore.PostgreSQL`, `Microsoft.EntityFrameworkCore.SqlServer`,
  `Pomelo.EntityFrameworkCore.MySql`, `MongoDB.EntityFrameworkCore`) and the `Migrations/` folder next to the `DbContext`.
  Follow the project's setup; never add `EnsureCreated()`/`Database.EnsureCreated` to a shared schema.
- Never edit a migration that has been applied anywhere: add a new one.

## Queries

- Capture what EF really emits with `query.ToQueryString()` (or `LogTo`/`EnableSensitiveDataLogging` in a test
  context) before explaining it. Watch for client evaluation, `Contains` on large lists, N+1 from lazy loading, and
  missing `AsNoTracking()` on read paths.
- Paginate with a deterministic `OrderBy`; deep `Skip/Take` on a large table becomes keyset paging (`Where` on the
  last key).

## Indices

- Declare the index in the model: `modelBuilder.Entity<Order>().HasIndex(o => new { o.CustomerId, o.CreatedAt })
  .HasDatabaseName("idx_orders_customer_created")` (partial: `.HasFilter(...)`, covering: `.IncludeProperties(...)`,
  unique: `.IsUnique()`), or the `[Index]` attribute. Then generate the migration: `dotnet ef migrations add
  AddIdxOrdersCustomerCreated`, and read the generated `Up`/`Down` (`CreateIndex`/`DropIndex`).
- The mapping alone changes nothing in production; the migration is the change unit. Review it: `Down` must reverse
  `Up`, and the index name must match the mapping.
- **Non-blocking builds on large tables:** SQL Server `.IsCreatedOnline()` (`ONLINE = ON`, edition permitting);
  PostgreSQL `.AreNullsDistinct`/`.IsCreatedConcurrently()` where the Npgsql provider version supports it, otherwise
  `migrationBuilder.Sql("CREATE INDEX CONCURRENTLY IF NOT EXISTS ...", suppressTransaction: true)` with a matching
  `DROP INDEX CONCURRENTLY IF EXISTS` in `Down`. MySQL: `ALGORITHM=INPLACE, LOCK=NONE` through raw SQL.
- Apply migrations as a separate deployment step (`dotnet ef migrations bundle`, or a one-shot job), not from
  `Program.cs` of every replica. This skill never runs `dotnet ef database update` against a shared environment.
