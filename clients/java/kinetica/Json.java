// The JSON object an operation's arguments make (Ops.java): keys in the order they are put, a null value left out.
package kinetica;

final class Json {
    private final StringBuilder text = new StringBuilder();

    private static String quoted(String s) {
        StringBuilder o = new StringBuilder("\"");
        for (char c : s.toCharArray()) {
            if (c == '"') o.append("\\\"");
            else if (c == '\\') o.append("\\\\");
            else if (c < ' ') o.append(String.format("\\u%04x", (int) c));
            else o.append(c);
        }
        return o.append('"').toString();
    }

    private void key(String k) {
        text.append(text.length() == 0 ? '{' : ',').append(quoted(k)).append(':');
    }

    void put(String k, String v) { if (v != null) { key(k); text.append(quoted(v)); } }
    /** A value that is JSON already (an object, nested arrays): written as it is. */
    void put(String k, String v, boolean json) { if (v != null) { key(k); text.append(json ? v : quoted(v)); } }
    void put(String k, Long v) { if (v != null) { key(k); text.append(v.longValue()); } }
    void put(String k, Double v) { if (v != null) { key(k); text.append(Double.toString(v)); } }
    void put(String k, Boolean v) { if (v != null) { key(k); text.append(v.booleanValue()); } }
    void put(String k, double[] v) {
        if (v == null) return;
        key(k);
        text.append('[');
        for (int i = 0; i < v.length; ++i) text.append(i == 0 ? "" : ",").append(Double.toString(v[i]));
        text.append(']');
    }
    void put(String k, long[] v) {
        if (v == null) return;
        key(k);
        text.append('[');
        for (int i = 0; i < v.length; ++i) text.append(i == 0 ? "" : ",").append(v[i]);
        text.append(']');
    }
    String end() { return text.length() == 0 ? "{}" : text.append('}').toString(); }
}
