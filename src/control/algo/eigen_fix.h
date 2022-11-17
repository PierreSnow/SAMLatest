// Fix IntelliSense bug making type errors appear when using Eigen3 library
/*
Attempts were made to propagate this fix project-wide by adding this file as
forcedInclude in settings.json. However, Meson using compile_commands.json
leads to forcedInclude being ignored.
Instead, you can include (or copy) this fix in every header that also includes
Eigen3 dependencies. However, the fix works occasionally at best.
*/
#if __INTELLISENSE__
#undef __ARM_NEON
#undef __ARM_NEON__
#endif
