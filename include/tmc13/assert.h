// The test model checks what it reads with assert(). A damaged file must be
// refused, not stop the program nor go on: here a failed check is an exception.
#undef assert
#ifdef __cplusplus
#  include <stdexcept>
#  define assert(x) \
    ((x) ? (void)0 : throw std::runtime_error("damaged file: " #x))
#else
#  define assert(x) ((void)0)
#endif
