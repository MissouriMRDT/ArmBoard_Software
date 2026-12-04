## Summary
<Briefly describe what this PR changes and why>

## Correctness
- [ ] Compiles with **0 errors** in STM32CubeIDE
- [ ] New application code is placed in `App/` (not outside `/* USER CODE BEGIN */` blocks in `Core/`)
- [ ] Code is regenerated if CubeMX configuration was updated.
- [ ] BOARD_REVISION_1 wrappers are used
- [ ] ISRs are short and only update variables / set a flag
- [ ] No blocking calls (i.e. HAL_Delay())
- [ ] Debugging statements are removed or have flag wrappers.
- [ ] Object oriented programming is used where applicable.

## Quality
- [ ] Member reviewed for correct formatting, code correctness, and quality.
- [ ] No magic numbers, #defines are used instead
- [ ] Variables, functions, and file names are descriptive and follow the standards
- [ ] Functions are broken up and are not overly long
- [ ] Reusable code is made into helper functions
- [ ] Global variables are used to a minimum
- [ ] Code is extensible where applicable
- [ ] Nested statements are kept to a minimum

## Git
- [ ] Submodule pointers (`Libs/RoveLib_STM32`) are intentional and not left on an unpushed commit
- [ ] Commit messages correctly describe what was changed
- [ ] Commit messages are short, descriptive, and follow the standard
- [ ] Commits are properly divided into digestible changes

## Documentation
- [ ] Documentation is updated to match current software
- [ ] Files have proper doxygen headers with description, authors, version, and date
- [ ] Functions have proper doxygen headers with descriptions and parameters
- [ ] Extra comments only describe complex code and aren't excessive

## Testing
- [ ] Bench tested on physical STM32 hardware
- [ ] End to end test: Basestation > Bridge > Board > RoveNode
- [ ] Intentionally tested for edge cases

## Additional Comments:
