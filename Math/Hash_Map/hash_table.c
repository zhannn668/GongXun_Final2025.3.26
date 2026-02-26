#include "hash_table.h"
#include <stdlib.h>

// 哈希函数
uint32_t hash_function(uint32_t key) {
    return key % HASH_TABLE_SIZE;
}

// 初始化哈希表
void hash_table_init(HashTable* ht) {
    for (int i = 0; i < HASH_TABLE_SIZE; i++) {
        ht->table[i] = NULL;
    }
    // 插入初始数据，1 代表红色，2 代表绿色，3 代表蓝色
    hash_table_insert(ht, 1, 3);
    hash_table_insert(ht, 2, 3);
    hash_table_insert(ht, 3, 3);
}

// 插入键值对
void hash_table_insert(HashTable* ht, uint32_t key, uint32_t value) {
    uint32_t index = hash_function(key);
    HashNode* new_node = (HashNode*)malloc(sizeof(HashNode));
    new_node->key = key;
    new_node->value = value;
    new_node->next = ht->table[index];
    ht->table[index] = new_node;
}

// 根据键查找值
uint8_t hash_table_lookup(HashTable* ht, uint32_t key) {
    uint32_t index = hash_function(key);
    HashNode* current = ht->table[index];
    while (current != NULL) {
        if (current->key == key) {
            return current->value;
        }
        current = current->next;
    }
    return 0; // 未找到返回 0
}

// 删除键值对
void hash_table_delete(HashTable* ht, uint32_t key) {
    uint32_t index = hash_function(key);
    HashNode* current = ht->table[index];
    HashNode* prev = NULL;
    while (current != NULL && current->key != key) {
        prev = current;
        current = current->next;
    }
    if (current == NULL) return;
    if (prev == NULL) {
        ht->table[index] = current->next;
    } else {
        prev->next = current->next;
    }
    free(current);
}    