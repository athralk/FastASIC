# 1. Preprocessor, lexer and parser

Files: `src/preprocessor.cpp`, `src/lexer.cpp`, `src/parser.cpp`, `include/ast.hpp`, `src/file_reader.cpp`.

These three stages turn Verilog text into a syntax tree. They check grammar only. Widths, names and drivers are checked later, by the [elaborator](02_elaborator.md).

```
text ──► preprocessor ──► text ──► lexer ──► tokens ──► parser ──► Module trees (AST)
```

## Preprocessor

**What it does:** text substitution before the language is read.

| Directive | Method |
|---|---|
| `` `define NAME text `` | stored in a name → text table. A body can continue over lines with `\`. |
| `` `define NAME(a, b) text `` | stored with its parameter list. At each use the arguments are split at top-level commas (commas inside brackets do not split), then each parameter name in the body is replaced by its argument. |
| `` `NAME `` | replaced by its text, which is preprocessed again, so macros can use macros |
| `` `undef `` | removes the entry |
| `` `ifdef `` / `` `ifndef `` / `` `elsif `` / `` `else `` / `` `endif `` | a stack of "is this branch live" flags. A line is copied only when every level of the stack is live. |
| `` `include "f" `` | an absolute path is used as is; otherwise it is looked up next to the including file, then in each `-I` folder. The included text is preprocessed recursively. Macros and includes nested more than 64 deep are an error, which catches recursive ones. |
| `-DNAME=value` | entered in the table before the file is read |

**Line numbers stay correct.** A line that a directive removes is replaced by an empty line, not deleted. So an error on line 120 of the file is still reported as line 120. Comments and strings are copied untouched, so a `` ` `` inside a string is not a directive.

## Lexer

**What it does:** splits the text into tokens: identifiers, keywords, numbers, operators and punctuation.

**Method:** a hand-written scanner, one character at a time, longest match first (`<<<` before `<<` before `<`). Each token keeps its line number.

- **Numbers:** `8'hFF`, `'b1010`, `4'sd3`, `12` and `1'bx` are read with their width, base, signedness and digits. `x` and `z` digits are kept and handled by the elaborator.
- **Escaped identifiers** (`\u_core.acc[3] `) run to the next whitespace, as the standard says.
- **Attributes** `(* keep *)` are skipped. The lexer looks ahead to tell `(*` (an attribute) from `(` followed by `*` (a multiplication in brackets).
- **Compiler directives** that need no meaning in synthesis (`` `timescale ``, `` `default_nettype ``) are skipped.

## Parser

**What it does:** builds one `Module` tree per module in the file (`include/ast.hpp`).

**Method: recursive descent.** There is one function per grammar rule: `parseModule`, `parsePortList`, `parseStatement`, `parseExpression`, and so on. Each function reads the tokens of its construct and calls the others for the parts inside. Verilog's grammar is almost LL(1), so one token of lookahead decides nearly everything.

**Expressions: precedence climbing.** Precedence climbing (an operator-precedence parser) reads `a + b * c << 2 == d ? e : f` in one loop instead of one function per precedence level:

```
parseExpr(min_prec):
    left = parseUnary()              # literals, names, selects, (..), {..}, unary ops, calls
    while next token is a binary operator with precedence >= min_prec:
        op = take operator
        right = parseExpr(precedence(op) + 1)   # +1: left-associative
        left = Binary(op, left, right)
    return left
```

`?:` has the lowest precedence and is right-associative, so it is handled on top of this loop. The precedence table is Verilog's: unary, then `**`, then `* / %`, then `+ -`, then shifts, relational, equality, `&`, `^`, `|`, `&&`, `||`, and finally `?:`.

**What it reads:**
- ANSI and classic port lists. A port's direction and its type may be declared separately (`output [3:0] y; reg [3:0] y;`).
- Parameters (`parameter`, `localparam`, typed and signed ones, `#(...)` overrides) and memories (`reg [7:0] mem [0:255]`).
- `assign`, `always`, `initial`, functions and tasks.
- Statements: `begin`/`end` blocks (named blocks may declare local variables), `if`, `case`/`casez`/`casex`, `for`, and blocking and non-blocking assignments. `while`, `repeat` and `forever` are rejected with a clear error, as are SystemVerilog keywords (`logic`, `always_ff`, ...).
- `generate` with `for`, `if` and `case`, and `genvar`.
- Instances with named or positional connections. An instance of a module defined nowhere is kept as written: the elaborator decides later whether it is an SRAM macro, a standard cell or an error.

**Named-block locals.** A variable declared inside `begin : name ... end` is renamed to `name.var` and hoisted to the module, marked block-local. Two blocks can then use the same local name without clashing, and the elaborator knows these temporaries need no latch.

**Errors** carry the line number and say what was expected (`line 42: expected ';' after the assignment`). Reserved words used as names (`small`, `and`) are rejected, as other tools do.

## Complexity

All three stages are linear in the size of the text. They take a few milliseconds even on 100k-line Hardcaml outputs.
