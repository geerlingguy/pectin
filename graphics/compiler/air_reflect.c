/* air_reflect.c - see air_reflect.h.
 *
 * !air.vertex, !air.fragment and !air.kernel hold { function, outputs, inputs }. An input is
 * { argument, kind, key, values, ... }. "air.location_index" has two values, index and count.
 * "air.struct_type_info" has a node with { offset, size, array length, type, name } for every field.
 * A field that is a struct has the same key and its node in front of it. A field of an argument buffer has
 * "air.indirect_argument" behind it: with its [[id(n)]] if it is a struct, else with a node like an input's. */
#include "air_reflect.h"
#include "air_metadata.h"

#include <stdio.h>

#include <llvm-c/BitReader.h>

/* Everything that belongs to a reflection, in one list to free. */
struct block { struct block *next; };
struct reflection {
   struct mf_air_reflection r;
   struct block *blocks;
   int failed;
};

static void *
take(struct reflection *r, size_t size)
{
   struct block *b = calloc(1, sizeof(*b) + size);
   if (!b) {
      r->failed = 1;
      return NULL;
   }
   b->next = r->blocks;
   r->blocks = b;
   return b + 1;
}

static const char *
copy(struct reflection *r, const char *s, size_t n)
{
   char *c = take(r, n + 1);
   if (c)
      memcpy(c, s, n);
   return c ? c : "";
}

static uint32_t
numeric_type(const char *s)
{
   static const struct { const char *name; uint32_t type; } kinds[] = {
      {"float", DT_FLOAT}, {"half", DT_HALF}, {"int", DT_INT}, {"uint", DT_UINT}, {"short", DT_SHORT},
      {"ushort", DT_USHORT}, {"char", DT_CHAR}, {"uchar", DT_UCHAR}, {"bool", DT_BOOL}, {"long", DT_LONG},
      {"ulong", DT_ULONG}, {"bfloat", DT_BFLOAT},
   };
   if (!strncmp(s, "packed_", 7))
      s += 7;
   for (unsigned i = 0; i < sizeof(kinds) / sizeof(*kinds); i++) {
      const size_t n = strlen(kinds[i].name);
      if (strncmp(s, kinds[i].name, n))
         continue;
      const uint32_t type = kinds[i].type;
      const char *rest = s + n;
      if (!*rest)
         return type;
      if (rest[0] < '2' || rest[0] > '4')
         continue;
      if (!rest[1])
         return type + (uint32_t)(rest[0] - '1');
      if ((type == DT_FLOAT || type == DT_HALF) && rest[1] == 'x' && rest[2] >= '2' && rest[2] <= '4' && !rest[3])
         return (type == DT_FLOAT ? DT_FLOAT2X2 : DT_HALF2X2) + (uint32_t)((rest[0] - '2') * 3 + rest[2] - '2');
   }
   return DT_NONE;
}

static void describe_struct(struct reflection *r, struct mf_air_type *type, const char *name, LLVMValueRef node, int depth);

/* The type of a value: a number, or a struct if there is a node with its fields. */
static void
describe_value(struct reflection *r, struct mf_air_type *type, const char *name, LLVMValueRef node, int depth)
{
   memset(type, 0, sizeof(*type));
   if (node)
      describe_struct(r, type, name, node, depth);
   else
      type->data_type = numeric_type(name);
}

static int read_input(struct reflection *r, LLVMValueRef node, struct mf_air_binding *b, int depth);

/* What "air.indirect_argument" adds to a field. */
static void
describe_argument(struct reflection *r, struct mf_air_member *m, LLVMValueRef node, int depth)
{
   struct mf_air_binding b;
   if (!LLVMIsAMDNode(node)) {
      m->id = (uint32_t)md_int(node, 0);
      return;
   }
   const int resource = read_input(r, node, &b, depth);
   m->id = b.index;
   if (!resource)
      return;   /* the type of a constant is known */
   struct mf_air_type type = {.access = b.access};
   if (b.kind == MF_AIR_TEXTURE) {
      type = b.type;
      type.data_type = DT_TEXTURE;
      type.access = b.access;
   } else if (b.kind == MF_AIR_SAMPLER) {
      type.data_type = DT_SAMPLER;
   } else {
      struct mf_air_type *element = take(r, sizeof(*element));
      if (!element)
         return;
      *element = b.type;
      type.data_type = DT_POINTER;
      type.element_type = element->data_type;
      type.element = element;
      type.size = b.size;
      type.align = b.align;
      type.constant = b.constant;
      type.argument_buffer = b.argument_buffer;
   }
   if (b.count > 1) {
      struct mf_air_type *element = take(r, sizeof(*element));
      if (!element)
         return;
      *element = type;
      type = (struct mf_air_type){.data_type = DT_ARRAY, .element_type = element->data_type, .length = b.count, .element = element};
   }
   m->type = type;
}

static void
describe_struct(struct reflection *r, struct mf_air_type *type, const char *name, LLVMValueRef node, int depth)
{
   type->data_type = DT_STRUCT;
   const unsigned n = depth < 16 && LLVMIsAMDNode(node) ? LLVMGetMDNodeNumOperands(node) : 0;
   LLVMValueRef *ops = n ? take(r, n * sizeof(*ops)) : NULL;
   struct mf_air_member *members = n ? take(r, (n / 5 + 1) * sizeof(*members)) : NULL;
   type->name = copy(r, name, strlen(name));
   if (!ops || !members)
      return;
   LLVMGetMDNodeOperands(node, ops);
   unsigned count = 0;
   for (unsigned i = 0; i < n;) {
      LLVMValueRef fields = NULL;
      for (; i + 1 < n && md_str(ops[i]); i += 2) {
         if (md_is(ops[i], "air.struct_type_info"))
            fields = ops[i + 1];
      }
      const char *tname = i + 5 <= n ? md_str(ops[i + 3]) : NULL, *mname = tname ? md_str(ops[i + 4]) : NULL;
      if (!mname)
         return;   /* a layout this does not know: a struct without fields */
      const uint32_t size = (uint32_t)md_int(ops[i + 1], 0), length = (uint32_t)md_int(ops[i + 2], 0);
      struct mf_air_member *m = &members[count++];
      m->name = copy(r, mname, strlen(mname));
      m->offset = (uint32_t)md_int(ops[i], 0);
      i += 5;
      if (length) {
         struct mf_air_type *element = take(r, sizeof(*element));
         if (!element)
            return;
         describe_value(r, element, tname, fields, depth + 1);
         m->type.data_type = DT_ARRAY;
         m->type.element_type = element->data_type;
         m->type.length = length;
         m->type.stride = size;
         m->type.element = element->data_type == DT_STRUCT ? element : NULL;
      } else {
         describe_value(r, &m->type, tname, fields, depth + 1);
      }
      if (i + 1 < n && md_is(ops[i], "air.indirect_argument")) {
         describe_argument(r, m, ops[i + 1], depth + 1);
         i += 2;
      }
   }
   type->members = members;
   type->member_count = count;
}

/* "texture2d<float, sample>", or "array<texture2d<float, sample>, 3>" */
static void
describe_texture(struct mf_air_type *type, const char *name)
{
   static const char *const kinds[] = {   /* MTLTextureType, without "texture" or "depth" */
      "1d", "1d_array", "2d", "2d_array", "2d_ms", "cube", "cube_array", "3d", "2d_ms_array", "_buffer",
   };
   if (!strncmp(name, "array<", 6))
      name += 6;
   if (!strncmp(name, "texture", 7)) {
      name += 7;
   } else if (!strncmp(name, "depth", 5)) {
      name += 5;
      type->depth = 1;
   }
   const size_t n = strcspn(name, "<");
   for (uint32_t i = 0; i < sizeof(kinds) / sizeof(*kinds); i++)
      if (strlen(kinds[i]) == n && !strncmp(name, kinds[i], n))
         type->texture_type = i;
   char element[16];
   const char *e = name[n] ? name + n + 1 : "";
   const size_t length = strcspn(e, ",>");
   snprintf(element, sizeof(element), "%.*s", (int)length, e);
   type->texel_type = numeric_type(element);
}

/* The resource that an input or a field of an argument buffer is. 0 for other inputs, with only their index. */
static int
read_input(struct reflection *r, LLVMValueRef node, struct mf_air_binding *b, int depth)
{
   LLVMValueRef ops[MAX_OPS];
   const unsigned n = md_ops(node, ops);
   const char *kind = n > 1 ? md_str(ops[1]) : NULL, *type = "", *name = "";
   *b = (struct mf_air_binding){.count = 1, .used = 1};
   if (!kind)
      return 0;
   LLVMValueRef fields = NULL;
   int64_t space = 0;
   for (unsigned i = 2; i < n; i++) {
      const char *key = md_str(ops[i]);
      LLVMValueRef value = i + 1 < n ? ops[i + 1] : NULL;
      if (!key)
         continue;
      if (!strcmp(key, "air.arg_unused"))
         b->used = 0;
      else if (!strcmp(key, "air.read_write"))
         b->access = 1;
      else if (!strcmp(key, "air.write"))
         b->access = 2;
      else if (!strcmp(key, "air.location_index")) {
         b->index = (uint32_t)md_int(value, 0);
         b->count = i + 2 < n ? (uint32_t)md_int(ops[i + 2], 1) : 1;
      } else if (!strcmp(key, "air.address_space"))
         space = md_int(value, 0);
      else if (!strcmp(key, "air.struct_type_info"))
         fields = value;
      else if (!strcmp(key, "air.arg_type_size"))
         b->size = (uint32_t)md_int(value, 0);
      else if (!strcmp(key, "air.arg_type_align_size"))
         b->align = (uint32_t)md_int(value, 0);
      else if (!strcmp(key, "air.arg_type_name") && md_str(value))
         type = md_str(value), i++;
      else if (!strcmp(key, "air.arg_name") && md_str(value))
         name = md_str(value), i++;
   }
   b->argument_buffer = !strcmp(kind, "air.indirect_buffer");
   if (!strcmp(kind, "air.buffer") || b->argument_buffer) {
      b->kind = space == 3 ? MF_AIR_THREADGROUP_MEMORY : MF_AIR_BUFFER;
      b->constant = space == 2;
      if (b->constant && b->align < 4)
         b->align = 4;   /* the least offset alignment of a constant buffer */
      describe_value(r, &b->type, type, fields, depth);
   } else if (!strcmp(kind, "air.texture")) {
      b->kind = MF_AIR_TEXTURE;
      describe_texture(&b->type, type);
   } else if (!strcmp(kind, "air.sampler")) {
      b->kind = MF_AIR_SAMPLER;
   } else {
      return 0;
   }
   b->name = copy(r, name, strlen(name));
   return 1;
}

static void
describe_input(struct reflection *r, LLVMValueRef node)
{
   LLVMValueRef ops[MAX_OPS];
   struct mf_air_binding b;
   if (read_input(r, node, &b, 0))
      r->r.bindings[r->r.count++] = b;
   else if (md_ops(node, ops) > 1 && md_is(ops[1], "air.vertex_input") && b.index < 32)
      r->r.attributes |= 1u << b.index;
}

static int
describe_function(struct reflection *r, LLVMModuleRef mod, const char *stage, const char *function)
{
   const unsigned count = LLVMGetNamedMetadataNumOperands(mod, stage);
   LLVMValueRef *functions = count ? take(r, count * sizeof(*functions)) : NULL;
   if (!functions)
      return 0;
   LLVMGetNamedMetadataOperands(mod, stage, functions);
   for (unsigned i = 0; i < count; i++) {
      LLVMValueRef ops[MAX_OPS];
      size_t len = 0;
      const char *name = md_ops(functions[i], ops) >= 3 ? function_name(ops[0], &len) : NULL;
      if (!name || (count > 1 && function && (strlen(function) != len || memcmp(function, name, len))))
         continue;
      const unsigned inputs = LLVMIsAMDNode(ops[2]) ? LLVMGetMDNodeNumOperands(ops[2]) : 0;
      LLVMValueRef *input = take(r, (inputs + 1) * sizeof(*input));
      r->r.bindings = take(r, (inputs + 1) * sizeof(*r->r.bindings));
      if (!input || !r->r.bindings)
         return 0;
      if (inputs)
         LLVMGetMDNodeOperands(ops[2], input);
      for (unsigned k = 0; k < inputs; k++)
         describe_input(r, input[k]);
      return 1;
   }
   return 0;
}

struct mf_air_reflection *
mf_air_reflect(const void *bitcode, size_t size, const char *function, char *err, size_t err_size)
{
   LLVMContextRef context = LLVMContextCreate();
   LLVMMemoryBufferRef buffer = LLVMCreateMemoryBufferWithMemoryRangeCopy(bitcode, size, "air");
   LLVMModuleRef mod = NULL;
   struct reflection *r = calloc(1, sizeof(*r));
   int found = 0;
   if (LLVMParseBitcodeInContext2(context, buffer, &mod)) {
      snprintf(err, err_size, "reflection: the function's AIR is not readable bitcode");
   } else if (r) {
      found = describe_function(r, mod, "air.vertex", function) || describe_function(r, mod, "air.fragment", function) ||
              describe_function(r, mod, "air.kernel", function);
      if (!found || r->failed)
         snprintf(err, err_size, "reflection: %s", r->failed ? "out of memory" : "no metadata for the function");
   }
   if (mod)
      LLVMDisposeModule(mod);
   LLVMDisposeMemoryBuffer(buffer);
   LLVMContextDispose(context);
   if (found && !r->failed)
      return &r->r;
   if (r)
      mf_air_reflection_free(&r->r);
   return NULL;
}

void
mf_air_reflection_free(struct mf_air_reflection *reflection)
{
   struct reflection *r = (struct reflection *)reflection;
   if (!r)
      return;
   for (struct block *b = r->blocks, *next; b; b = next) {
      next = b->next;
      free(b);
   }
   free(r);
}
