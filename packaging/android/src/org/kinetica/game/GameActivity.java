// The Android package's activity: Qt's, plus a game controller's sticks and buttons handed to the C++ reader
// (editor/Gamepad_android.cpp) - Qt 6 passes a pad's buttons as keys but drops its sticks. Bluetooth or USB, any pad
// Android maps: the left stick X Y, the right stick Z RZ, the triggers LTRIGGER RTRIGGER (or BRAKE GAS). Its window takes the
// camera's cutout too: else the phone keeps a black band on that side. Qt's showFullScreen sets the cutout mode back to
// DEFAULT (QtDisplayManager.setSystemUiVisibility), so the mode is put back whenever the window's attributes change.
package org.kinetica.game;

import android.os.Build;
import android.os.Bundle;
import android.view.InputDevice;
import android.view.KeyEvent;
import android.view.MotionEvent;
import android.view.WindowManager;

import org.qtproject.qt.android.bindings.QtActivity;

public class GameActivity extends QtActivity {
    private static native void padAxes(float leftX, float leftY, float rightX, float rightY, float leftTrigger, float rightTrigger);
    private static native void padButton(String control, boolean down);

    private static boolean fromPad(int source) {
        return (source & InputDevice.SOURCE_JOYSTICK) == InputDevice.SOURCE_JOYSTICK
            || (source & InputDevice.SOURCE_GAMEPAD) == InputDevice.SOURCE_GAMEPAD;
    }

    @Override
    public void onCreate(Bundle state) {
        if (Build.VERSION.SDK_INT >= 28) intoCutout(getWindow().getAttributes()); // before the window is first laid out
        super.onCreate(state);
    }

    @Override
    public void onWindowAttributesChanged(WindowManager.LayoutParams p) {
        super.onWindowAttributesChanged(p);
        if (Build.VERSION.SDK_INT >= 28 && p.layoutInDisplayCutoutMode != WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES)
            intoCutout(p); // Qt's full screen just set DEFAULT: this call comes back here once, with the mode already ours
    }

    private void intoCutout(WindowManager.LayoutParams p) {
        p.layoutInDisplayCutoutMode = WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
        getWindow().setAttributes(p);
    }

    @Override
    public boolean dispatchGenericMotionEvent(MotionEvent e) {
        if (!fromPad(e.getSource()) || e.getAction() != MotionEvent.ACTION_MOVE) return super.dispatchGenericMotionEvent(e);
        padAxes(e.getAxisValue(MotionEvent.AXIS_X), -e.getAxisValue(MotionEvent.AXIS_Y), // up positive, as the desktop's
                e.getAxisValue(MotionEvent.AXIS_Z), -e.getAxisValue(MotionEvent.AXIS_RZ),
                Math.max(e.getAxisValue(MotionEvent.AXIS_LTRIGGER), e.getAxisValue(MotionEvent.AXIS_BRAKE)),
                Math.max(e.getAxisValue(MotionEvent.AXIS_RTRIGGER), e.getAxisValue(MotionEvent.AXIS_GAS)));
        return true;
    }

    @Override
    public boolean dispatchKeyEvent(KeyEvent e) {
        String control = null;
        switch (e.getKeyCode()) { // by their place on the pad, as Linux's BTN_SOUTH...
            case KeyEvent.KEYCODE_BUTTON_A: control = "a"; break;
            case KeyEvent.KEYCODE_BUTTON_B: control = "b"; break;
            case KeyEvent.KEYCODE_BUTTON_X: control = "x"; break;
            case KeyEvent.KEYCODE_BUTTON_Y: control = "y"; break;
            case KeyEvent.KEYCODE_BUTTON_L1: control = "left_bumper"; break;
            case KeyEvent.KEYCODE_BUTTON_R1: control = "right_bumper"; break;
            case KeyEvent.KEYCODE_BUTTON_SELECT: control = "back"; break;
            case KeyEvent.KEYCODE_BUTTON_START: control = "start"; break;
        }
        if (control == null || !fromPad(e.getSource())) return super.dispatchKeyEvent(e);
        if (e.getAction() == KeyEvent.ACTION_DOWN || e.getAction() == KeyEvent.ACTION_UP) padButton(control, e.getAction() == KeyEvent.ACTION_DOWN);
        return true; // a pad's B is not the phone's Back
    }
}
