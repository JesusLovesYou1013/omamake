#include "keytext.h"

#include <QKeySequence>

QString KeyText::sequence(int key, int modifiers) const
{
    switch (key) {
    case Qt::Key_Shift:
    case Qt::Key_Control:
    case Qt::Key_Alt:
    case Qt::Key_AltGr:
    case Qt::Key_Meta:
    case Qt::Key_Super_L:
    case Qt::Key_Super_R:
    case Qt::Key_Hyper_L:
    case Qt::Key_Hyper_R:
    case Qt::Key_CapsLock:
    case Qt::Key_NumLock:
    case Qt::Key_ScrollLock:
    case Qt::Key_unknown:
    case 0:
        return QString();
    default:
        break;
    }
    // Shift+Tab arrives as Backtab: it's Shift and Tab.
    if (key == Qt::Key_Backtab) {
        key = Qt::Key_Tab;
        modifiers |= Qt::ShiftModifier;
    }
    const Qt::KeyboardModifiers held = Qt::KeyboardModifiers(modifiers)
                                       & (Qt::ControlModifier | Qt::ShiftModifier | Qt::AltModifier | Qt::MetaModifier);
    return QKeySequence(QKeyCombination(held, Qt::Key(key))).toString(QKeySequence::PortableText);
}

QString KeyText::normal(const QString &sequence) const
{
    if (sequence.isEmpty())
        return QString();
    return QKeySequence::fromString(sequence, QKeySequence::PortableText).toString(QKeySequence::PortableText);
}

QString KeyText::show(const QString &sequence) const
{
    QString out = sequence;
    out.replace(QStringLiteral("Meta+"), QStringLiteral("Super+"));
    return out;
}
