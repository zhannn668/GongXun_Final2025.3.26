#ifndef HASH_TABLE_H
#define HASH_TABLE_H

#include <stdint.h>

#define HASH_TABLE_SIZE 4

// 定义哈希表节点
typedef struct HashNode {
    uint32_t key;
    uint32_t value;
    struct HashNode* next;
} HashNode;

// 定义哈希表
typedef struct {
    HashNode* table[HASH_TABLE_SIZE];
} HashTable;

// 初始化哈希表
void hash_table_init(HashTable* ht);

// 插入键值对
void hash_table_insert(HashTable* ht, uint32_t key, uint32_t value);

// 根据键查找值
uint8_t hash_table_lookup(HashTable* ht, uint32_t key);

// 删除键值对
void hash_table_delete(HashTable* ht, uint32_t key);

#endif    