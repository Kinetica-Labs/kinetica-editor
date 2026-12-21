// Lex Python in the document only. Previewing untrusted code never starts a worker.
#include "GraphCodeView.h"

#include <QFontDatabase>
#include <QRegularExpression>
#include <QSet>
#include <QSyntaxHighlighter>

namespace graphui {
namespace {

const QColor keyword("#d5a8ff"), type("#66dfca"), function("#ffda88"), literal("#ffb38e");
const QColor stringValue("#b6dc92"), field("#8acbff"), comment("#90a5bb"), special("#ff9fbc");

class PythonHighlighter final : public QSyntaxHighlighter {
public:
    using QSyntaxHighlighter::QSyntaxHighlighter;

private:
    // The state records the delimiter that must be closed on a subsequent line.
    enum State { Plain, Single, Double, TripleSingle, TripleDouble };

    int quoted(const QString& text, int start, int pos, int state) {
        const QChar quote = state == Single || state == TripleSingle ? '\'' : '"';
        const int width = state == TripleSingle || state == TripleDouble ? 3 : 1;
        const QString delimiter(width, quote);
        while (pos < text.size()) {
            if (text[pos] == '\\') {
                pos += 2;
            } else if (text[pos] == quote && QStringView(text).mid(pos, width) == delimiter) {
                pos += width;
                int next = pos;
                while (next < text.size() && text[next].isSpace()) ++next;
                const bool key = next < text.size() && text[next] == ':';
                setFormat(start, pos - start, key ? field : stringValue);
                return pos;
            } else {
                ++pos;
            }
        }
        if (width == 3 || pos > text.size()) setCurrentBlockState(state);
        setFormat(start, text.size() - start, stringValue);
        return text.size();
    }

    void highlightBlock(const QString& text) override {
        static const QSet<QString> keywords{
            "and","as","assert","async","await","break","class","continue","def","del","elif",
            "else","except","finally","for","from","global","if","import","in","is","lambda",
            "nonlocal","not","or","pass","raise","return","try","while","with","yield"};
        static const QSet<QString> types{
            "bool","bytes","complex","dict","float","frozenset","int","list","object","set","str","tuple"};
        // Consume an entire string before looking for another token, including '#' and escapes.
        static const QRegularExpression token(QStringLiteral(
            R"(#|(?i:r[bf]?|[bf]r?|u)?(?:'''|"""|'|")|[\p{L}_][\p{L}\p{N}\p{M}_]*|)"
            R"(0[xX][\da-fA-F_]+|0[bB][01_]+|0[oO][0-7_]+|(?:\d[\d_]*(?:\.[\d_]*)?|\.\d[\d_]*)(?:[eE][+-]?\d[\d_]*)?[jJ]?)"));
        setCurrentBlockState(Plain);
        int pos = 0;
        if (previousBlockState() > Plain) pos = quoted(text, 0, 0, previousBlockState());
        QString previous;
        while (pos < text.size()) {
            const auto match = token.match(text, pos);
            if (!match.hasMatch()) break;
            const int start = match.capturedStart();
            pos = match.capturedEnd();
            const auto word = match.captured();
            if (word == "#") {
                setFormat(start, text.size() - start, comment);
                break;
            }
            if (word.endsWith('\'') || word.endsWith('"')) {
                const int state = word.endsWith("'''") ? TripleSingle : word.endsWith("\"\"\"") ? TripleDouble :
                                  word.endsWith('\'') ? Single : Double;
                pos = quoted(text, start, pos, state);
                previous.clear();
                continue;
            }
            int next = pos;
            while (next < text.size() && text[next].isSpace()) ++next;
            const bool call = next < text.size() && text[next] == '(';
            const int length = pos - start;
            if (keywords.contains(word)) setFormat(start, length, keyword);
            else if (word.front().isDigit() || word.front() == '.' || word == "True" || word == "False" || word == "None")
                setFormat(start, length, literal);
            else if (previous == "def") setFormat(start, length, function);
            else if (word.startsWith("KINETICA_") || word.startsWith("kinetica_") || word == "ed")
                setFormat(start, length, special);
            // Kinetica annotations (LidarScan, Angle, ...) and user classes follow PascalCase.
            else if (previous == "class" || types.contains(word) || word.front().isUpper())
                setFormat(start, length, type);
            else if (call || (start && text[start-1] == '@')) setFormat(start, length, function);
            else if (word == "self" || word == "cls" || (next < text.size() && text[next] == ':'))
                setFormat(start, length, field);
            previous = word;
        }
    }
};

} // namespace

GraphCodeView::GraphCodeView(QWidget* parent) : QPlainTextEdit(parent) {
    setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    setTabStopDistance(4 * fontMetrics().horizontalAdvance(' '));
    setStyleSheet("QPlainTextEdit { background: #111923; color: #d8e5f2; padding: 4px; }");
    new PythonHighlighter(document());
}

} // namespace graphui
