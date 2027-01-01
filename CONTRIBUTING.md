# Contributing

Thanks for considering a contribution.

## Before opening a pull request

1. Search existing issues and discussions.
2. For a substantial change, open an issue describing the problem and proposed API.
3. Keep platform-specific code out of `include/ort` core modules.
4. Add or update native tests for algorithm changes.
5. Document units, assumptions, limitations, and hardware tested.

## Development

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

Use C++17. Keep public headers self-contained and avoid third-party dependencies
in the core.

## Pull request checklist

- [ ] The change solves a stated problem.
- [ ] Tests cover expected behavior and relevant edge cases.
- [ ] Documentation and examples are updated.
- [ ] Hardware claims identify the exact board and test setup.
- [ ] No credentials, personal data, or generated build files are included.

Be respectful and constructive in review discussions.
