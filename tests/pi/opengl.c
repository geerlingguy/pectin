// SPDX-License-Identifier: MIT
// Reports the OpenGL renderer and draws one red triangle offscreen.
// clang -DGL_SILENCE_DEPRECATION -framework OpenGL opengl.c -o opengl
#include <OpenGL/OpenGL.h>
#include <OpenGL/gl.h>
#include <OpenGL/glext.h>
#include <stdio.h>

static void probe(const char *label, const CGLPixelFormatAttribute *attrs) {
    CGLPixelFormatObj pf = NULL;
    CGLContextObj ctx = NULL;
    GLint n = 0;
    CGLError e = CGLChoosePixelFormat(attrs, &pf, &n);
    printf("%s: choose %s, %d formats\n", label, CGLErrorString(e), n);
    if (!pf) return;
    e = CGLCreateContext(pf, NULL, &ctx);
    CGLDestroyPixelFormat(pf);
    printf("%s: context %s\n", label, CGLErrorString(e));
    if (!ctx) return;
    CGLSetCurrentContext(ctx);
    printf("%s: %s / %s / %s\n", label, glGetString(GL_VENDOR), glGetString(GL_RENDERER), glGetString(GL_VERSION));
    GLuint fb, rb[2];
    glGenFramebuffersEXT(1, &fb);
    glGenRenderbuffersEXT(2, rb);
    glBindFramebufferEXT(GL_FRAMEBUFFER_EXT, fb);
    glBindRenderbufferEXT(GL_RENDERBUFFER_EXT, rb[0]);
    glRenderbufferStorageEXT(GL_RENDERBUFFER_EXT, GL_RGBA8, 64, 64);
    glFramebufferRenderbufferEXT(GL_FRAMEBUFFER_EXT, GL_COLOR_ATTACHMENT0_EXT, GL_RENDERBUFFER_EXT, rb[0]);
    glBindRenderbufferEXT(GL_RENDERBUFFER_EXT, rb[1]);
    glRenderbufferStorageEXT(GL_RENDERBUFFER_EXT, GL_DEPTH_COMPONENT24, 64, 64);
    glFramebufferRenderbufferEXT(GL_FRAMEBUFFER_EXT, GL_DEPTH_ATTACHMENT_EXT, GL_RENDERBUFFER_EXT, rb[1]);
    printf("%s: framebuffer 0x%x (0x8cd5 is complete)\n", label, glCheckFramebufferStatusEXT(GL_FRAMEBUFFER_EXT));
    glViewport(0, 0, 64, 64);
    glClearColor(0, 0, 1, 1);
    glEnable(GL_DEPTH_TEST);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glColor3f(1, 0, 0);
    glBegin(GL_TRIANGLES);
    glVertex3f(-.5f, -.5f, 0);
    glVertex3f(.5f, -.5f, 0);
    glVertex3f(0, .5f, 0);
    glEnd();
    glFinish();
    unsigned char mid[4] = {0}, edge[4] = {0};
    glReadPixels(32, 32, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, mid);
    glReadPixels(1, 62, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, edge);
    printf("%s: RESULT middle %d,%d,%d (want 255,0,0) corner %d,%d,%d (want 0,0,255) error 0x%x\n", label,
           mid[0], mid[1], mid[2], edge[0], edge[1], edge[2], glGetError());
    CGLSetCurrentContext(NULL);
    CGLDestroyContext(ctx);
}

int main(void) {
    CGLRendererInfoObj info;
    GLint n = 0;
    if (!CGLQueryRendererInfo(0xffffffff, &info, &n))
        for (GLint i = 0; i < n; i++) {
            GLint id = 0, acc = 0;
            CGLDescribeRenderer(info, i, kCGLRPRendererID, &id);
            CGLDescribeRenderer(info, i, kCGLRPAccelerated, &acc);
            printf("renderer %d: id 0x%x accelerated %d\n", i, id, acc);
        }
    const CGLPixelFormatAttribute any[] = { kCGLPFAColorSize, 24, kCGLPFADepthSize, 24, 0 };
    const CGLPixelFormatAttribute hw[] = { kCGLPFAAccelerated, kCGLPFAColorSize, 24, kCGLPFADepthSize, 24, 0 };
    const CGLPixelFormatAttribute sw[] = { kCGLPFARendererID, kCGLRendererGenericFloatID, kCGLPFAColorSize, 24, kCGLPFADepthSize, 24, 0 };
    probe("any", any);
    probe("accelerated", hw);
    probe("software", sw);
    return 0;
}
