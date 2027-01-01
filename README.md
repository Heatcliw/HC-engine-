# HC-engine-
My physical engine

## Версии

Версия всех крейтов задаётся в `[workspace.package].version` корневого
`Cargo.toml`. Формат тега — `v<version>`, например `v0.75.5-alpha` (Otsu).

1. Обнови версию и поля `release` и `stage` в `[workspace.metadata.hc]`.
   Для стабильной версии без суффикса укажи `stage = "stable"`.
2. Выполни `cargo check --workspace` и `bash scripts/version.sh --check`
   (нужен Python 3.11+). Закоммить `Cargo.toml` и `Cargo.lock` вместе.
3. После обновления манифеста или Cargo.lock в main GitHub Actions создаёт тег.
   Скрипт проверяет совпадение HEAD с origin/main и сохраняет существующие теги.
