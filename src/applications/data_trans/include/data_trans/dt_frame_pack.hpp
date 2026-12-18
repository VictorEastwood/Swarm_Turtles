#ifndef DT_FRAME_PACK_HPP
#define DT_FRAME_PACK_HPP

/*
// Macro to define packed structures
#ifndef _MSC_VER
#define #pragma pack(1)
 __Declaration__) __Declaration__ __attribute__((packed))
#else
#define #pragma pack(1)
 __Declaration__) \
    __pragma(pack(push, 1)) __Declaration__ __pragma(pack(pop))
#endif
*/

#define ARRAY_LENGTH(X) (sizeof(X) / sizeof(X[0]))

#define PROTOCOL_LENGTH(X) ((size_t)(X[2] | X[3] << 8))

#define TRANSFORM_ARRAY(DEST, SRC, MULTIPLY)                                   \
  for (size_t _CNT = 0; _CNT < sizeof(SRC) / sizeof(SRC[0]); ++_CNT) {         \
    DEST[_CNT] = SRC[_CNT] / MULTIPLY;                                         \
  }

#define TRANSFORM_ARRAY_INT24(DEST, SRC, MULTIPLY)                             \
  for (size_t _CNT = 0; _CNT < sizeof(SRC) / sizeof(SRC[0]); ++_CNT) {         \
    DEST[_CNT] = ParseInt24(SRC[_CNT]) / MULTIPLY;                             \
  }

#define TRY_MALLOC_NEW_NODE(NODE_POINTER, NODE_TYPE)                           \
  if (!NODE_POINTER) {                                                         \
    void *p = malloc(sizeof(NODE_TYPE));                                       \
    if (p != NULL) {                                                           \
      NODE_POINTER = (NODE_TYPE *)p;                                           \
      memset(p, 0, sizeof(NODE_TYPE));                                         \
    } else {                                                                   \
      printf("Memory allocation failed, please increase heap size to support " \
             "protocol unpack.\r\n");                                          \
      return 0;                                                                \
    }                                                                          \
  }



#endif // !DT_FRAME_PACK_HPP