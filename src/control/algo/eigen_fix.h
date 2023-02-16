// Fix IntelliSense bug making type errors appear when using Eigen3 library
// https://github.com/microsoft/vscode-cpptools/issues/7413
/*
Attempts were made to propagate this fix project-wide by adding this file as
forcedInclude in settings.json. However, Meson using compile_commands.json
leads to forcedInclude being ignored.
Instead, one can include (or copy) this fix in every header that also includes
Eigen3 dependencies. But the fix does not seem to work anyway...
*/
#if __INTELLISENSE__
#ifdef __ARM_NEON
#undef __ARM_NEON
#endif
#ifdef __ARM_NEON__
#undef __ARM_NEON__
#endif
#endif
