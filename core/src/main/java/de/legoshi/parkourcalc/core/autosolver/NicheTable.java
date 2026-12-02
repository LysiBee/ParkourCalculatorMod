package de.legoshi.parkourcalc.core.autosolver;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public final class NicheTable {

    private final Map<Long, SearchNode> elites = new HashMap<Long, SearchNode>();

    public void offer(long niche, double score, SolverState state, int parent, int mask, float yaw, int depth) {
        SearchNode current = elites.get(niche);
        if (current == null || score > current.score) {
            elites.put(niche, new SearchNode(state.copy(), parent, mask, yaw, depth, score, niche));
        }
    }

    public void offer(SearchNode node) {
        SearchNode current = elites.get(node.niche);
        if (current == null || node.score > current.score) {
            elites.put(node.niche, node);
        }
    }

    public void merge(NicheTable other) {
        for (SearchNode node : other.elites.values()) {
            offer(node);
        }
    }

    public int size() {
        return elites.size();
    }

    public List<SearchNode> ranked(int limit) {
        List<SearchNode> list = new ArrayList<SearchNode>(elites.values());
        Collections.sort(list, new Comparator<SearchNode>() {
            @Override
            public int compare(SearchNode a, SearchNode b) {
                return Double.compare(b.score, a.score);
            }
        });
        if (list.size() > limit) {
            return new ArrayList<SearchNode>(list.subList(0, limit));
        }
        return list;
    }
}
