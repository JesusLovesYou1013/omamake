#pragma once

// A pressed key as a shortcut's text (owner, GB-097: the Keyboard Bindings window records a binding by its
// keys being pressed). QML's key events give a key code and the modifiers held; only QKeySequence knows
// every key's name, so the window asks here. The text is Qt's portable form ("Ctrl+Shift+H", "Meta+P",
// "F5"), the same text a Shortcut's sequence takes, so it is what's saved; show() is how the window writes
// it (Meta is the Super key on this desktop).

#include <QObject>
#include <QString>

class KeyText : public QObject {
    Q_OBJECT

public:
    using QObject::QObject;

    // The key with the modifiers held, "" for a modifier on its own (Shift, Ctrl, Alt, Super, AltGr,
    // Caps Lock...), which is still being held for a key to come. The keypad's own flag is left out:
    // the 5 on the keypad is the same 5.
    Q_INVOKABLE QString sequence(int key, int modifiers) const;
    // A sequence in Qt's own order and spelling ("shift+ctrl+h" → "Ctrl+Shift+H"), so two ways of writing
    // the same keys compare equal (the duplicate check).
    Q_INVOKABLE QString normal(const QString &sequence) const;
    // A saved sequence as the window shows it: Meta as Super.
    Q_INVOKABLE QString show(const QString &sequence) const;
};
