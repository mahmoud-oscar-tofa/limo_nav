// The four calls serve.py needs from llama.cpp, as plain C functions (Python's ctypes cannot read
// llama.cpp's structs safely: they change with every version).
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "llama.h"
#include "mtmd.h"

struct Vla {
    llama_model *model = nullptr;
    llama_context *ctx = nullptr;
    mtmd_context *eyes = nullptr;
    llama_batch_ext *batch = nullptr;
    int n_embd = 0;                     // floats per picture token (with Qwen3-VL's three extra layers)
    // the last prompt, still in the model's memory: only what comes after the first difference is run
    std::vector<int32_t> ids, pos;      // pos: t, then h, then w of every token
    std::vector<int32_t> row;           // row of embd per token, -1: a word
    std::vector<float> embd;
};

static void log_problems(ggml_log_level level, const char *text, void *) {
    if (level == GGML_LOG_LEVEL_WARN || level == GGML_LOG_LEVEL_ERROR) fputs(text, stderr);
}

extern "C" {

void vla_free(Vla *v) {
    if (!v) return;
    if (v->batch) llama_batch_ext_free(v->batch);
    if (v->eyes) mtmd_free(v->eyes);
    if (v->ctx) llama_free(v->ctx);
    if (v->model) llama_model_free(v->model);
    delete v;
}

Vla *vla_load(const char *model, const char *mmproj, int n_ctx, int threads) {
    llama_log_set(log_problems, nullptr);
    mtmd_log_set(log_problems, nullptr);
    // Dockerfile.laptop: llama.cpp's ready-made build has the GPU part in a file of its own
    if (const char *folder = getenv("VLA_BACKENDS")) ggml_backend_load_all_from_path(folder);
    llama_backend_init();
    auto *v = new Vla;

    auto mp = llama_model_default_params();
    const char *layers = getenv("VLA_GPU_LAYERS");
    mp.n_gpu_layers = layers && *layers ? atoi(layers) : 999;       // the rest runs on the CPU
    v->model = llama_model_load_from_file(model, mp);
    if (!v->model) { vla_free(v); return nullptr; }

    auto cp = llama_context_default_params();
    cp.n_ctx = n_ctx;
    cp.n_batch = cp.n_ubatch = 512;
    cp.n_seq_max = 1;
    cp.n_outputs_max = 1;               // only the last token's word is asked for
    cp.n_threads = cp.n_threads_batch = threads;
    cp.flash_attn_type = LLAMA_FLASH_ATTN_TYPE_ENABLED;
    cp.type_k = cp.type_v = GGML_TYPE_Q8_0;     // half the memory of f16
    v->ctx = llama_init_from_model(v->model, cp);
    if (!v->ctx) { vla_free(v); return nullptr; }

    auto ep = mtmd_context_params_default();
    ep.use_gpu = true;
    ep.print_timings = false;
    ep.n_threads = threads;
    ep.flash_attn_type = LLAMA_FLASH_ATTN_TYPE_ENABLED;
    ep.warmup = false;                  // serve.py's warmup does it at the size that is used
    v->eyes = mtmd_init_from_file(mmproj, v->model, ep);
    if (!v->eyes) { vla_free(v); return nullptr; }

    v->batch = llama_batch_ext_init(v->ctx);
    v->n_embd = llama_model_n_embd_inp(v->model);
    return v;
}

int vla_n_embd(const Vla *v) { return v->n_embd; }

// Two frames (RGB, w x h) that belong together -> their tokens in out (room for max_tokens); returns
// how many, or -1.
int vla_look(Vla *v, const uint8_t *first, const uint8_t *second, int w, int h, float *out, int max_tokens) {
    mtmd_bitmap *frames[2] = {mtmd_bitmap_init(w, h, first), mtmd_bitmap_init(w, h, second)};
    mtmd_input_part parts[2] = {};
    const mtmd_input_part *list[2] = {&parts[0], &parts[1]};
    for (int i = 0; i < 2; i++) {
        mtmd_bitmap_set_mergeable(frames[i], true);
        mtmd_bitmap_set_is_video(frames[i], true);
        parts[i].bitmap = frames[i];
    }
    mtmd_input_chunks *chunks = mtmd_input_chunks_init();
    int n = -1;
    if (mtmd_tokenize_from_parts(v->eyes, chunks, list, 2, false) == 0) {
        for (size_t i = 0; i < mtmd_input_chunks_size(chunks); i++) {
            const mtmd_input_chunk *c = mtmd_input_chunks_get(chunks, i);
            if (mtmd_input_chunk_get_type(c) != MTMD_INPUT_CHUNK_TYPE_IMAGE) continue;
            const int got = (int) mtmd_input_chunk_get_n_tokens(c);
            if (n >= 0 || got > max_tokens || mtmd_encode_chunk(v->eyes, c) != 0) { n = -1; break; }
            memcpy(out, mtmd_get_output_embd(v->eyes), sizeof(float) * got * v->n_embd);
            n = got;
        }
    }
    mtmd_input_chunks_free(chunks);
    mtmd_bitmap_free(frames[0]);
    mtmd_bitmap_free(frames[1]);
    return n;
}

static void forget(Vla *v) {
    llama_memory_clear(llama_get_memory(v->ctx), true);
    v->ids.clear();
}

// The likeliest answer to a prompt of n tokens. pos: n times t, n times h, n times w. is_picture: 1 for a
// token that takes the next row of embd. Returns the number of tokens in out (at most max_new), or
// -1 (failed), -2 (prompt too long). reused: tokens that were still in memory.
int vla_answer(Vla *v, int n, const int32_t *ids, const int32_t *pos, const uint8_t *is_picture, const float *embd,
               int max_new, int32_t *out, int *reused) {
    *reused = 0;
    if (n < 1) return -1;
    if (n + max_new > (int) llama_n_ctx(v->ctx)) return -2;
    const size_t width = v->n_embd;
    std::vector<int32_t> row(n, -1);
    int rows = 0;
    for (int i = 0; i < n; i++) if (is_picture[i]) row[i] = rows++;

    // how much of it is the same as last time
    const int old_n = (int) v->ids.size();
    int keep = 0;
    while (keep < std::min(old_n, n - 1)) {
        const int i = keep;
        bool same = ids[i] == v->ids[i] && (row[i] < 0) == (v->row[i] < 0);
        for (int k = 0; same && k < 3; k++) same = pos[k * n + i] == v->pos[k * old_n + i];
        if (same && row[i] >= 0)
            same = !memcmp(embd + row[i] * width, v->embd.data() + v->row[i] * width, width * sizeof(float));
        if (!same) break;
        keep++;
    }
    // all tokens of a picture share one t, and memory is cleared by t: never cut inside a picture
    while (keep > 0 && (pos[keep] == pos[keep - 1] || (keep < old_n && v->pos[keep] == v->pos[keep - 1]))) keep--;
    if (keep == 0 || !llama_memory_seq_rm(llama_get_memory(v->ctx), 0, pos[keep - 1] + 1, -1)) {
        forget(v);
        keep = 0;
    }
    *reused = keep;

    for (int at = keep; at < n;) {
        const int end = std::min(n, at + (int) llama_n_batch(v->ctx));
        llama_batch_ext_clear(v->batch);
        for (int i = at; i < end; i++) {
            int32_t k;
            if (row[i] < 0) {
                k = llama_batch_ext_add_token(v->batch, 0, ids[i]);
                if (k >= 0) llama_batch_ext_set_pos(v->batch, k, &pos[i]);
            } else {
                k = llama_batch_ext_add_embd(v->batch, 0, {embd + row[i] * width, 1, width});
                const llama_pos p[4] = {pos[i], pos[n + i], pos[2 * n + i], 0};
                if (k >= 0) llama_batch_ext_set_pos(v->batch, k, p);
            }
            if (k < 0) { forget(v); return -1; }
            llama_batch_ext_set_output_logits(v->batch, k, i == n - 1);
        }
        if (llama_process(v->ctx, LLAMA_PROCESS_TYPE_DECODE, v->batch) != 0) { forget(v); return -1; }
        at = end;
    }
    v->ids.assign(ids, ids + n);
    v->pos.assign(pos, pos + 3 * n);
    v->row = row;
    v->embd.assign(embd, embd + rows * width);

    const llama_vocab *vocab = llama_model_get_vocab(v->model);
    const int n_vocab = llama_vocab_n_tokens(vocab);
    llama_pos next = *std::max_element(pos, pos + 3 * n) + 1;
    int got = 0;
    while (got < max_new) {
        const float *logits = llama_get_logits_ith(v->ctx, -1);
        if (!logits) { forget(v); return -1; }
        const llama_token best = (llama_token) (std::max_element(logits, logits + n_vocab) - logits);
        if (llama_vocab_is_eog(vocab, best)) break;
        out[got++] = best;
        if (got == max_new) break;
        llama_batch_ext_clear(v->batch);
        const int32_t k = llama_batch_ext_add_token(v->batch, 0, best);
        if (k < 0) { forget(v); return -1; }
        llama_batch_ext_set_pos(v->batch, k, &next);
        llama_batch_ext_set_output_logits(v->batch, k, true);
        next++;
        if (llama_process(v->ctx, LLAMA_PROCESS_TYPE_DECODE, v->batch) != 0) { forget(v); return -1; }
    }
    return got;
}

}
