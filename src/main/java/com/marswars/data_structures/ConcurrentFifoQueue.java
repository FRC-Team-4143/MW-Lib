package com.marswars.data_structures;

import java.util.ArrayList;
import java.util.LinkedList;
import java.util.List;
import java.util.Objects;

/**
 * A fixed-size queue shared between threads. When it is full, adding drops the oldest element.
 * Every method holds a lock for a few operations at most.
 */
public class ConcurrentFifoQueue<T> {
    // Unlike ArrayDeque, LinkedList accepts null elements
    private final LinkedList<T> elements_ = new LinkedList<>();
    private final int capacity_;

    /**
     * @param capacity the most elements the queue holds
     */
    public ConcurrentFifoQueue(int capacity) {
        if (capacity <= 0) {
            throw new IllegalArgumentException("Capacity must be > 0");
        }
        capacity_ = capacity;
    }

    /** Adds to the end, dropping the oldest element if the queue is full. */
    public synchronized void add(T value) {
        if (elements_.size() == capacity_) {
            elements_.removeFirst();
        }
        elements_.addLast(value);
    }

    /**
     * Removes the oldest element.
     *
     * @return the element, or null if the queue is empty
     */
    public synchronized T poll() {
        return elements_.pollFirst();
    }

    /**
     * Removes everything, so each element is handed out once.
     *
     * @return the non-null elements, oldest first
     */
    public synchronized List<T> drain() {
        List<T> result = toList();
        elements_.clear();
        return result;
    }

    /**
     * Copies the queue without changing it.
     *
     * @return the non-null elements, oldest first
     */
    public synchronized List<T> toList() {
        List<T> result = new ArrayList<>(elements_);
        result.removeIf(Objects::isNull);
        return result;
    }

    /**
     * @return true if there are no non-null elements
     */
    public synchronized boolean isEmpty() {
        return elements_.stream().allMatch(Objects::isNull);
    }

    /**
     * @return the most elements the queue holds
     */
    public int capacity() {
        return capacity_;
    }

    /**
     * @return true if the next {@link #add} will drop an element
     */
    public synchronized boolean isFull() {
        return elements_.size() == capacity_;
    }
}
