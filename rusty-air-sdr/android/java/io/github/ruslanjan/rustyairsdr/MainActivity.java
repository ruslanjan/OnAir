// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.ruslanjan.rustyairsdr;

import android.app.NativeActivity;
import android.content.Intent;
import android.database.Cursor;
import android.net.Uri;
import android.os.Process;
import android.provider.OpenableColumns;

import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;

/**
 * The activity of RustyAirSDR. All of the app is in the native library (NativeActivity loads it); this class adds
 * the one thing that native code cannot do: the file picker of the system, whose answer comes to onActivityResult.
 *
 * The native code calls pickFile() and then takePicked() once for each frame until the answer is there. The picked
 * file is copied into the files folder of the app ("picked"), because the native code reads files by their path.
 * See docs/ANDROID.md.
 */
public class MainActivity extends NativeActivity {
    private static final int REQUEST_PICK = 0x5241;
    /** Most bytes of a picked file (a long IQ recording). */
    private static final long MAX_BYTES = 8L * 1024 * 1024 * 1024;

    private final Object lock = new Object();
    /** A picker is open or its file is being copied. */
    private boolean busy;
    /** The answer: null = none yet, "" = the user picked nothing, "!text" = an error, else the path of the copy. */
    private String result;

    /**
     * Android destroys the activity (Back on an older Android, a change of the configuration that the manifest does
     * not list, "Don't keep activities", or the native code closed its window). The process ends here, so that the
     * next activity starts in a new process with a new native thread. There are two causes:
     * - NativeActivity.onDestroy() waits until the native thread (android_main) returns. That thread runs the window
     *   loop, which does not return for this event, so the wait would stop the thread of the user interface for ever.
     * - The window loop can be made only once in a process, so a second activity in this process cannot show the app.
     * Android starts the activity again in a new process when the user comes back to it.
     */
    @Override
    protected void onDestroy() {
        // no super.onDestroy(): see above
        Process.killProcess(Process.myPid());
    }

    /** Opens the file picker. Returns false when a picker is open already. Called from the native thread. */
    public boolean pickFile() {
        synchronized (lock) {
            if (busy) return false;
            busy = true;
            result = null;
        }
        runOnUiThread(new Runnable() {
            @Override public void run() {
                // the document picker of the system; some phones have only the older "get content" picker
                for (String action : new String[] { Intent.ACTION_OPEN_DOCUMENT, Intent.ACTION_GET_CONTENT }) {
                    try {
                        Intent i = new Intent(action);
                        i.addCategory(Intent.CATEGORY_OPENABLE);
                        i.setType("*/*");
                        startActivityForResult(i, REQUEST_PICK);
                        return;
                    } catch (Exception e) {
                        // try the next one
                    }
                }
                answer("!this phone has no file picker");
            }
        });
        return true;
    }

    /** The answer of the picker, once (see the field "result"); null while there is none. */
    public String takePicked() {
        synchronized (lock) {
            String r = result;
            result = null;
            return r;
        }
    }

    private void answer(String r) {
        synchronized (lock) {
            result = r;
            busy = false;
        }
    }

    @Override
    protected void onActivityResult(int request, int code, Intent data) {
        super.onActivityResult(request, code, data);
        if (request != REQUEST_PICK) return;
        final Uri uri = (code == RESULT_OK && data != null) ? data.getData() : null;
        if (uri == null) {
            answer("");
            return;
        }
        // the copy of a long recording takes time: not on the thread of the user interface
        new Thread(new Runnable() {
            @Override public void run() {
                String r;
                try {
                    r = copy(uri);
                } catch (Exception e) {
                    r = "!" + e;
                }
                answer(r);
            }
        }, "pick-copy").start();
    }

    /** The file name of a picked document without a folder part. */
    private String nameOf(Uri uri) {
        String name = null;
        try (Cursor c = getContentResolver().query(uri, new String[] { OpenableColumns.DISPLAY_NAME }, null, null, null)) {
            if (c != null && c.moveToFirst()) name = c.getString(0);
        } catch (Exception e) {
            // no name: use the last part of the address
        }
        if (name == null || name.isEmpty()) name = uri.getLastPathSegment();
        if (name == null) name = "file";
        name = name.substring(Math.max(name.lastIndexOf('/'), name.lastIndexOf('\\')) + 1).replace(':', '_');
        return name.isEmpty() || name.startsWith(".") ? "file" + name : name;
    }

    /** Copies the document into the folder "picked" (older copies are deleted first). Returns the path of the copy. */
    private String copy(Uri uri) throws Exception {
        File base = getExternalFilesDir(null);
        if (base == null) base = getCacheDir();
        File dir = new File(base, "picked");
        File[] old = dir.listFiles();
        if (old != null) for (File f : old) f.delete();
        if (!dir.isDirectory() && !dir.mkdirs()) return "!the folder " + dir + " could not be made";
        File to = new File(dir, nameOf(uri));
        try (InputStream in = getContentResolver().openInputStream(uri)) {
            if (in == null) return "!the file could not be opened";
            try (OutputStream out = new FileOutputStream(to)) {
                byte[] b = new byte[1 << 16];
                long total = 0;
                for (int n; (n = in.read(b)) >= 0; ) {
                    total += n;
                    if (total > MAX_BYTES) {
                        out.close();
                        to.delete();
                        return "!the file is too large";
                    }
                    out.write(b, 0, n);
                }
            }
        }
        return to.getAbsolutePath();
    }
}
