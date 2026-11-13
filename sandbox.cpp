#include <iostream>
#include <string>
#include <vector>
#include <algorithm>
#include <climits>
using namespace std;

long long buildCost(const string& s, long long A, long long B) {
    int n = s.size();
    vector<int> row(n + 1, 0);
    vector<int> L(n, 0);

    for (int i = n - 1; i >= 0; --i) {
        int best = 0;
        for (int j = 0; j < i; ++j) {
            row[j] = (s[i] == s[j]) ? row[j + 1] + 1 : 0;
            best = max(best, min(row[j], i - j));
        }
        L[i] = best;
    }

    vector<long long> dp(n + 1, LLONG_MAX);
    dp[0] = 0;
    for (int i = 0; i < n; ++i) {
        dp[i + 1] = min(dp[i + 1], dp[i] + A);
        if (L[i] * A > B)
            dp[i + L[i]] = min(dp[i + L[i]], dp[i] + B);
    }
    return dp[n];
}

int main() {
    long long a, b;
    string s;
    cin >> a; cin >> b; cin >> s;
    cout << buildCost(s, a, b);

}