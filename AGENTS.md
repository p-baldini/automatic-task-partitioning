# Code style

- Prefer functional coding style and immutable data structures, where it does not affect performance.
- Use 120 characters line length and 4 spaces indentation.
- In python, avoid the _function notation; instead, create functions with normal names and do not include them in the __all__ list.
- Adopt a clean coding style; avoid considering special cases that are not supposed to occur due to functions/methods description or to the use of the class method.
- Most classes and files should not exceed 100 lines of code – documentation excluded; this is just an indication, not a strict rule.
- In C/C++, use Allman brackets, and put a space between if/elif/while/do/for and the round parenthesis.
- Docstrings should be short and informative.
- Avoid "hacks" whenever possible; prefer general and sound solutions.

# Operational rules

- Never commit or modify the git history.
- Whenever you override a user decision, state it in bold.
- Before performing expensive operations (time, energy, or cost), notify the user and ask for permission; this can be done only once in repetitive tasks in the same session.
- Never delete files; you can, at most, move them to a backup file and remove their use.
